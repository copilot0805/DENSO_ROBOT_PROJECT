#!/usr/bin/env python3
"""st3215_gripper_node: điều khiển kẹp Waveshare ST3215 cho MoveIt.

Phục vụ  /hand_controller/follow_joint_trajectory  (nhóm hand: gripper_gear_right_joint, đơn vị rad).
Phát     /rc5/gripper/position_rad   (std_msgs/Float64)  vị trí kẹp đọc từ servo, rad
         /rc5/gripper/status         (std_msgs/Float64MultiArray)  [ticks, rad, tải, dòng, nhiệt độ, điện áp]
Nhận     /gripper/command            (std_msgs/String)   'open' | 'close' | số rad, để thử tay

rc5_trajectory_executor (gripper_backend:=external) đọc /rc5/gripper/position_rad rồi gộp vào /joint_states.
Chỉ một node được phát /joint_states nên node này KHÔNG phát /joint_states.

Hành trình đo bằng ticks: ticks_open/ticks_close trong config/st3215.yaml, đo bằng
`ros2 run rc5_gripper st3215_probe --free`. Đích phải nằm trong chặn cơ khí: ép vào chặn làm servo quá tải.

Lệnh từ action và từ topic chạy cùng một hàm _move: theo dõi tới đích / chạm vật / quá giờ.
Khi chạm vật, đích được đổi thành chỗ chạm + squeeze_ticks để không ép hết lực mãi.
Nếu servo đang báo lỗi bảo vệ (quá tải, quá dòng, quá nhiệt) thì tắt/bật lực giữ một lần trước khi ra lệnh.
"""
import threading
import time

import rclpy
from control_msgs.action import FollowJointTrajectory
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from std_msgs.msg import Float64, Float64MultiArray, String

from rc5_gripper.gripper_logic import ERR_PROTECT, GripperMap, MoveWatcher, error_text, parse_command

GRIPPER_JOINT = 'gripper_gear_right_joint'
OK, INVALID_GOAL, INVALID_JOINTS, GOAL_TOL = 0, -1, -2, -5


class St3215GripperNode(Node):
    def __init__(self, backend=None):
        super().__init__('st3215_gripper')
        p = self.declare_parameter
        port = p('port', '/dev/serial/by-id/usb-1a86_USB_Single_Serial_5ABA005110-if00').value
        baud = int(p('baudrate', 1000000).value)
        servo_id = int(p('servo_id', 1).value)
        self.speed = int(p('speed', 2400).value)
        self.acc = int(p('acc', 50).value)
        self.map = GripperMap(
            ticks_open=int(p('ticks_open', 1265).value), ticks_close=int(p('ticks_close', 2478).value),
            rad_open=float(p('rad_open', 1.48353).value), rad_close=float(p('rad_close', 0.087266).value))
        self.poll_hz = float(p('poll_hz', 20.0).value)
        self.tol_ticks = int(p('tol_ticks', 15).value)
        self.stall_s = float(p('stall_s', 0.3).value)
        self.timeout_s = float(p('timeout_s', 5.0).value)
        self.stall_is_success = bool(p('stall_is_success', True).value)
        self.squeeze_ticks = int(p('squeeze_ticks', 40).value)
        self.max_outside_ticks = int(p('max_outside_ticks', 150).value)
        self.action_name = p('action_name', '/hand_controller/follow_joint_trajectory').value

        if backend is None:
            from rc5_gripper.servo_backend import St3215Backend
            backend = St3215Backend(port, baud, servo_id)
        self.backend = backend
        try:
            self.backend.open()  # ném ServoError nếu không mở được; main() thử lại
        except Exception:
            super().destroy_node()
            raise

        self._lock = threading.Lock()
        self._state = None
        self._state_t = 0.0
        self._busy = False
        self._fail = 0
        self._last_err = 0

        cbg = ReentrantCallbackGroup()
        self._pos_pub = self.create_publisher(Float64, '/rc5/gripper/position_rad', 10)
        self._st_pub = self.create_publisher(Float64MultiArray, '/rc5/gripper/status', 10)
        self.create_subscription(String, '/gripper/command', self._on_command, 10, callback_group=cbg)
        self.create_timer(1.0 / self.poll_hz, self._poll, callback_group=cbg)
        self._server = ActionServer(
            self, FollowJointTrajectory, self.action_name, execute_callback=self._execute,
            goal_callback=self._goal_cb, cancel_callback=lambda _g: CancelResponse.ACCEPT, callback_group=cbg)

        self._poll()
        st = self._get_state(1.0)
        if st is None:
            self.get_logger().warning('Servo mở được nhưng chưa đọc được trạng thái')
        else:
            self.get_logger().info('Kẹp ST3215 sẵn sàng: ticks=%d (≈ %.3f rad), điện áp %.1f V, nhiệt độ %d °C'
                                   % (st.ticks, self.map.ticks_to_rad(st.ticks), st.voltage, st.temperature))
            off = self.map.outside_travel(st.ticks)
            if off > self.max_outside_ticks:
                self.get_logger().error(
                    'Vị trí hiện tại %d nằm ngoài hành trình [%d, %d] tới %d ticks: sẽ TỪ CHỐI mọi lệnh kẹp. '
                    'Hiệu chuẩn lại: ros2 run rc5_gripper st3215_probe --center, rồi --free để đo hành trình'
                    % (st.ticks, self.map.ticks_open, self.map.ticks_close, off))
            if st.error:
                self.get_logger().warning('Servo đang báo lỗi: %s' % error_text(st.error))
        self.get_logger().info('Hành trình: mở=%d, đóng=%d ticks <-> %.4f, %.4f rad'
                               % (self.map.ticks_open, self.map.ticks_close, self.map.rad_open, self.map.rad_close))

    # ------------------------------------------------------------ đọc servo
    def _poll(self):
        with self._lock:
            st = self.backend.read_state()
        if st is None:
            self._fail += 1
            exc = getattr(self.backend, 'last_exception', None)
            if self._fail >= 5:
                self.get_logger().warning('Đọc servo lỗi liên tiếp %d lần (USB tuột? nguồn HAT? chương trình khác '
                                          'dùng chung cổng?)%s' % (self._fail, ': %s' % exc if exc else ''),
                                          throttle_duration_sec=2.0)
            if self._fail % 40 == 0 and hasattr(self.backend, 'reopen'):   # ~2 s ở 20 Hz
                with self._lock:
                    try:
                        self.backend.reopen()
                        self.get_logger().info('Đã mở lại cổng servo')
                    except Exception as e:
                        self.get_logger().warning('Mở lại cổng servo chưa được: %s' % e, throttle_duration_sec=5.0)
            return
        self._fail = 0
        with self._lock:
            self._state = st
            self._state_t = time.monotonic()
        if st.error != self._last_err:
            if st.error:
                self.get_logger().warning('Servo báo lỗi: %s (byte %d)' % (error_text(st.error), st.error))
            else:
                self.get_logger().info('Servo hết báo lỗi')
            self._last_err = st.error
        rad = self.map.ticks_to_rad(st.ticks)
        self._pos_pub.publish(Float64(data=rad))
        msg = Float64MultiArray()
        msg.data = [float(st.ticks), rad, float(st.load), float(st.current), float(st.temperature), st.voltage,
                    float(st.error)]
        self._st_pub.publish(msg)

    def _get_state(self, max_age):
        with self._lock:
            if self._state is None or time.monotonic() - self._state_t > max_age:
                return None
            return self._state

    def _write(self, ticks):
        with self._lock:
            return self.backend.write_pos(ticks, self.speed, self.acc)

    def _try_begin(self):
        with self._lock:
            if self._busy:
                return False
            self._busy = True
            return True

    def _end(self):
        with self._lock:
            self._busy = False

    # ------------------------------------------------------------ lệnh tay
    def _on_command(self, msg):
        ticks = parse_command(msg.data, self.map)
        if ticks is None:
            self.get_logger().error("Lệnh kẹp không hiểu: '%s' (dùng open, close hoặc số rad)" % msg.data)
            return
        if not self._try_begin():
            self.get_logger().error("Bỏ lệnh '%s': kẹp đang chạy lệnh khác" % msg.data)
            return
        try:
            code, text = self._move(ticks, lambda: False)
        finally:
            self._end()
        log = self.get_logger().info if code == OK else self.get_logger().error
        log("Lệnh '%s' -> %d ticks: %s" % (msg.data, ticks, text))

    # ------------------------------------------------------------ chạy một lệnh
    def _move(self, ticks, cancel_requested):
        """Ra lệnh tới `ticks` và theo dõi. Trả về (mã lỗi, mô tả); mã là 'canceled' nếu bị huỷ."""
        log = self.get_logger()
        st = self._get_state(1.0)
        if st is None:
            return INVALID_GOAL, 'chưa đọc được vị trí servo, không ra lệnh kẹp'
        off = self.map.outside_travel(st.ticks)
        if off > self.max_outside_ticks:
            # servo chế độ vị trí đi thẳng trong 0..4095: từ vị trí ngoài hành trình nó có thể quay ngược chiều
            # và ép vào chặn cơ khí, nên không ra lệnh
            return INVALID_GOAL, ('servo đang ở %d ticks, ngoài hành trình [%d, %d] tới %d ticks; hiệu chuẩn lại '
                                  'bằng st3215_probe --center và đo bằng --free'
                                  % (st.ticks, self.map.ticks_open, self.map.ticks_close, off))
        if st.error & ERR_PROTECT:
            log.warning('Servo đang ở trạng thái bảo vệ (%s): tắt/bật lực giữ để hồi' % error_text(st.error))
            with self._lock:
                self.backend.recover()
        if not self._write(ticks):
            return INVALID_GOAL, 'servo không trả lời lệnh ghi'
        log.info('Kẹp: %d -> %d ticks' % (st.ticks, ticks))

        watcher = MoveWatcher(ticks, time.monotonic(), tol_ticks=self.tol_ticks, stall_s=self.stall_s,
                              timeout_s=self.timeout_s)
        dt = 1.0 / self.poll_hz
        while rclpy.ok():
            if cancel_requested():
                st = self._get_state(1.0)
                if st is not None:
                    self._write(st.ticks)  # giữ nguyên chỗ đang đứng
                return 'canceled', 'đã huỷ'
            st = self._get_state(0.5)
            if st is not None:
                r = watcher.update(st.ticks, time.monotonic())
                if r == 'reached':
                    return OK, 'tới đích (%d ticks)' % st.ticks
                if r == 'stalled':
                    text = 'dừng ở %d ticks, đích %d (có thể đang kẹp vật), tải %d' % (st.ticks, ticks, st.load)
                    if self.squeeze_ticks >= 0:
                        hold = self.map.toward_close(st.ticks, self.squeeze_ticks)
                        # chỉ giảm lực: đích mới cùng chiều và gần hơn đích cũ
                        if (hold - st.ticks) * (ticks - st.ticks) > 0 and abs(hold - st.ticks) < abs(ticks - st.ticks):
                            self._write(hold)
                            text += ', giữ đích %d' % hold
                    if self.stall_is_success:
                        log.warning('Kẹp ' + text)
                        return OK, text
                    return GOAL_TOL, text
                if r == 'timeout':
                    return GOAL_TOL, 'không tới đích sau %.1f s' % self.timeout_s
            time.sleep(dt)
        return GOAL_TOL, 'ROS đang tắt'

    # ------------------------------------------------------------ action
    def _goal_cb(self, _goal):
        if not self._try_begin():
            self.get_logger().error('Từ chối lệnh kẹp: đang chạy lệnh khác')
            return GoalResponse.REJECT
        return GoalResponse.ACCEPT

    def _execute(self, gh):
        try:
            return self._run(gh)
        finally:
            self._end()

    def _run(self, gh):
        res = FollowJointTrajectory.Result()
        traj = gh.request.trajectory
        names = list(traj.joint_names)
        if GRIPPER_JOINT not in names or not traj.points:
            code, text = INVALID_JOINTS, 'quỹ đạo kẹp phải có %s và ít nhất một điểm' % GRIPPER_JOINT
        else:
            rad = float(traj.points[-1].positions[names.index(GRIPPER_JOINT)])
            ticks = self.map.rad_to_ticks(rad)
            self.get_logger().info('MoveIt: kẹp tới %.3f rad (%d ticks)' % (rad, ticks))
            code, text = self._move(ticks, lambda: gh.is_cancel_requested)
        if code == 'canceled':
            gh.canceled()
            res.error_code = OK
            return res
        res.error_code = code
        res.error_string = '' if code == OK else text
        if code == OK:
            gh.succeed()
        else:
            self.get_logger().error('Lệnh kẹp lỗi: ' + text)
            gh.abort()
        return res

    def destroy_node(self):
        try:
            self.backend.close()
        finally:
            super().destroy_node()


def main(args=None):
    from rc5_gripper.servo_backend import ServoError
    rclpy.init(args=args)
    node = None
    t_first = None
    t_last_print = 0.0
    try:
        while rclpy.ok():
            try:
                node = St3215GripperNode()
                break
            except ServoError as e:
                # thường là HAT chưa được usbipd attach vào WSL: chờ và thử lại, không thoát
                now = time.monotonic()
                if t_first is None or now - t_last_print >= 30.0:
                    print('[st3215_gripper] LỖI: %s\n[st3215_gripper] Đã "usbipd attach" HAT vào WSL chưa? '
                          'Node thử mở lại mỗi 3 s.' % e, flush=True)
                    t_last_print = now
                    t_first = t_first or now
                time.sleep(3.0)
    except KeyboardInterrupt:
        pass
    except Exception as e:  # lỗi tham số
        print('[st3215_gripper] %s' % e, flush=True)
        rclpy.try_shutdown()
        return 1
    if node is None:
        rclpy.try_shutdown()
        return 0
    if t_first is not None:
        node.get_logger().info('Đã mở được cổng servo sau %.0f s' % (time.monotonic() - t_first))
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
