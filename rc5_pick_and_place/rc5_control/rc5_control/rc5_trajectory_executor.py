#!/usr/bin/env python3
"""rc5_trajectory_executor: đưa quỹ đạo MoveIt xuống RC5.

Phục vụ hai action mà MoveIt gọi (đúng tên trong moveit_controllers.yaml):
  /arm_controller/follow_joint_trajectory    nhóm arm (joint_1..joint_6)
  /hand_controller/follow_joint_trajectory   kẹp (gripper_gear_right_joint), chỉ khi gripper_backend:=virtual
và phát /joint_states (arm lấy từ robot, kẹp lấy từ kẹp ảo hoặc kẹp thật) để MoveIt/RViz biết trạng thái.

Kẹp (tham số `gripper_backend`):
  virtual   kẹp ảo trong node (chỉ hiển thị trong RViz), node này phục vụ cả hand_controller.
  external  kẹp thật do node khác (rc5_gripper) phục vụ hand_controller; node này chỉ đọc
            /rc5/gripper/position_rad để đưa vào /joint_states.

Hai chế độ (tham số `mode`):
  sim  robot ảo trong node, không cần RC5. Dùng để thử toàn bộ chuỗi MoveIt -> node.
  hw   đọc /rc5/curjnt_deg (do rs232_bridge_node phát) và gửi gói "j1..j6#LEN" tới /serial_tx.
       Mặc định TẮT: phải gọi service  ~/enable  (SetBool, data: true)  mới chạy lệnh thật.

RC5 không nhận thời gian cho từng điểm (TASK32 chạy DRIVEA @P với SPEED cố định) nên node bám theo
HÌNH DẠNG đường đi, không bám theo thời gian của MoveIt. Xem path_follower.py.

Jog liên tục (bảng dạy, giữ nút): topic  ~/jog  (sensor_msgs/JointState, position = đích 6 khớp, rad).
Bảng dạy phát đích mới ~20 lần/s khi đang giữ nút; node đuổi theo đích (jog_follower.py). Gửi JointState
không có position = dừng ngay; không nhận được gì sau jog_timeout_s (0.3 s) cũng tự dừng (người chết tay).
Trạng thái jog phát trên ~/jog_state (String): idle | active | lỗi: ...
"""
import math
import threading
import time

import rclpy
from control_msgs.action import FollowJointTrajectory
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64, Float64MultiArray, String
from std_srvs.srv import SetBool

from rc5_control.jog_follower import JogFollower
from rc5_control.path_follower import (ARM_JOINTS, PathFollower, build_frame, check_limits, linf,
                                       order_trajectory)
from rc5_control.sim_robot import SimRobot

GRIPPER_JOINT = 'gripper_gear_right_joint'

# mã lỗi của control_msgs/FollowJointTrajectory.Result
OK, INVALID_GOAL, INVALID_JOINTS, PATH_TOL, GOAL_TOL = 0, -1, -2, -4, -5


class Rc5TrajectoryExecutor(Node):
    def __init__(self):
        super().__init__('rc5_trajectory_executor')
        p = self.declare_parameter
        self.mode = p('mode', 'sim').value
        if self.mode not in ('sim', 'hw'):
            raise ValueError("mode phải là 'sim' hoặc 'hw'")
        self.arm_ns = p('arm_action', '/arm_controller/follow_joint_trajectory').value
        self.hand_ns = p('hand_action', '/hand_controller/follow_joint_trajectory').value
        # giới hạn khớp của VS-6577 (độ), cùng giá trị với keyboard_jog
        self.lo = list(p('lim_lo', [-170.0, -100.0, -119.0, -190.0, -120.0, -360.0]).value)
        self.hi = list(p('lim_hi', [170.0, 135.0, 169.0, 190.0, 120.0, 360.0]).value)
        self.margin = float(p('margin_deg', 5.0).value)
        # gating (đọc lại mỗi lần nhận quỹ đạo nên đổi được bằng `ros2 param set`)
        p('max_lead_deg', 3.5)
        p('max_inflight', 3)
        p('tol_reach_deg', 0.3)
        p('min_step_deg', 1.0)
        p('timeout_s', 3.0)
        # jog liên tục (đọc lại mỗi lần bắt đầu jog)
        p('jog_lead_deg', 2.0)
        p('jog_max_inflight', 3)
        p('jog_min_step_deg', 0.5)
        p('jog_timeout_s', 0.3)
        p('jog_stall_s', 3.0)
        self.fb_timeout = float(p('fb_timeout_s', 0.5).value)
        self.start_tol = float(p('start_tol_deg', 3.0).value)
        eol = p('eol', 'crlf').value
        self.eol = '\r' if eol == 'cr' else '\r\n'
        self.rate_hz = float(p('rate_hz', 50.0).value)
        # robot ảo
        sim_speed = float(p('sim_speed_deg_s', 40.0).value)
        sim_q0 = list(p('sim_initial_deg', [0.0] * 6).value)
        # kẹp ảo (chưa có driver kẹp thật)
        self.g_min = float(p('gripper_min_rad', 0.087266).value)
        self.g_max = float(p('gripper_max_rad', 1.48353).value)
        self.g_speed = float(p('gripper_speed_rad_s', 1.5).value)
        self._g = float(p('gripper_initial_rad', 0.087266).value)
        self._g_target = self._g
        self.gripper_backend = p('gripper_backend', 'virtual').value
        if self.gripper_backend not in ('virtual', 'external'):
            raise ValueError("gripper_backend phải là 'virtual' hoặc 'external'")
        self._g_fb = None   # thời điểm nhận vị trí kẹp thật gần nhất

        if len(self.lo) != 6 or len(self.hi) != 6 or len(sim_q0) != 6:
            raise ValueError('lim_lo, lim_hi, sim_initial_deg phải đủ 6 phần tử')

        self._lock = threading.Lock()
        self._cur = None
        self._last_fb = 0.0
        self._arm_busy = False
        self._hand_busy = False
        self._jog = None            # JogFollower khi đang jog
        self._jog_msg_t = 0.0       # lúc nhận lệnh jog gần nhất
        self._jog_text = None
        self._jog_block = False     # sau lỗi: bỏ qua lệnh jog tới khi nhả nút (lệnh dừng / ngừng phát)
        self.enabled = (self.mode == 'sim')
        self._last_tick = time.monotonic()

        cbg = ReentrantCallbackGroup()
        self._js_pub = self.create_publisher(JointState, '/joint_states', 10)
        if self.mode == 'sim':
            self._sim = SimRobot(sim_q0, speed_deg_s=sim_speed)
            self._cur = list(self._sim.q)
            self._last_fb = time.monotonic()
        else:
            self._sim = None
            self._tx_pub = self.create_publisher(String, '/serial_tx', 10)
            self.create_subscription(Float64MultiArray, '/rc5/curjnt_deg', self._on_curjnt, 10,
                                     callback_group=cbg)
        if self.gripper_backend == 'external':
            self.create_subscription(Float64, '/rc5/gripper/position_rad', self._on_gripper, 10,
                                     callback_group=cbg)
        self.create_service(SetBool, '~/enable', self._on_enable, callback_group=cbg)
        self.create_subscription(JointState, '~/jog', self._on_jog, 10, callback_group=cbg)
        self._jog_pub = self.create_publisher(
            String, '~/jog_state', QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self._jog_status('idle')
        self.create_timer(1.0 / self.rate_hz, self._on_timer, callback_group=cbg)

        self._arm_server = ActionServer(
            self, FollowJointTrajectory, self.arm_ns, execute_callback=self._exec_arm,
            goal_callback=self._arm_goal_cb, cancel_callback=self._cancel_cb, callback_group=cbg)
        if self.gripper_backend == 'virtual':
            self._hand_server = ActionServer(
                self, FollowJointTrajectory, self.hand_ns, execute_callback=self._exec_hand,
                goal_callback=self._hand_goal_cb, cancel_callback=self._cancel_cb, callback_group=cbg)

        if self.mode == 'sim':
            self.get_logger().info('Chế độ SIM: robot ảo trong node (không gửi gì ra cổng nối tiếp).')
        else:
            self.get_logger().warning(
                'Chế độ HW: đang TẮT. Kiểm tra robot, tay sẵn sàng nhấn E-STOP rồi bật bằng: '
                'ros2 service call /rc5_trajectory_executor/enable std_srvs/srv/SetBool "{data: true}"')
        if self.gripper_backend == 'virtual':
            self.get_logger().warning('Kẹp là kẹp ẢO (chỉ hiển thị trong RViz), chưa điều khiển kẹp thật.')
        else:
            self.get_logger().info('Kẹp thật: đọc vị trí từ /rc5/gripper/position_rad, lệnh kẹp do rc5_gripper phục vụ.')

    # ------------------------------------------------------------ trạng thái
    def _on_curjnt(self, msg):
        if len(msg.data) < 6:
            return
        with self._lock:
            self._cur = [float(x) for x in msg.data[:6]]
            self._last_fb = time.monotonic()

    def _on_gripper(self, msg):
        with self._lock:
            self._g = float(msg.data)
            self._g_target = self._g
            self._g_fb = time.monotonic()

    def _get_cur(self):
        with self._lock:
            if self._cur is None:
                return None, float('inf')
            return list(self._cur), time.monotonic() - self._last_fb

    def _on_enable(self, request, response):
        self.enabled = bool(request.data)
        if not self.enabled:
            with self._lock:
                if self._jog is not None:
                    self._jog.stop()
        response.success = True
        response.message = 'ĐÃ BẬT' if self.enabled else 'ĐÃ TẮT'
        self.get_logger().warning('Bộ chạy quỹ đạo: %s' % response.message)
        return response

    def _on_timer(self):
        now = time.monotonic()
        dt = min(now - self._last_tick, 0.1)
        self._last_tick = now
        with self._lock:
            if self._sim is not None:
                self._sim.step(dt)
                self._cur = list(self._sim.q)
                self._last_fb = now
            if self.gripper_backend == 'virtual':
                # kẹp ảo đi dần tới đích
                d = self._g_target - self._g
                step = self.g_speed * dt
                self._g = self._g_target if abs(d) <= step else self._g + math.copysign(step, d)
            cur = None if self._cur is None else list(self._cur)
            age = now - self._last_fb
            g = self._g
            g_age = None if self._g_fb is None else now - self._g_fb
        self._jog_step(now, cur, age)
        if cur is None or age > 1.0:
            # mất phản hồi: ngừng phát để MoveIt biết trạng thái đã cũ
            self.get_logger().warning('Không có phản hồi vị trí từ robot -> ngừng phát /joint_states',
                                   throttle_duration_sec=2.0)
            return
        if self.gripper_backend == 'external' and (g_age is None or g_age > 2.0):
            self.get_logger().warning(
                'Chưa nhận (hoặc đã mất) vị trí kẹp thật trên /rc5/gripper/position_rad: dùng giá trị cuối/ban đầu',
                throttle_duration_sec=5.0)
        js = JointState()
        js.header.stamp = self.get_clock().now().to_msg()
        js.name = ARM_JOINTS + [GRIPPER_JOINT]
        js.position = [math.radians(v) for v in cur] + [g]
        self._js_pub.publish(js)

    # ------------------------------------------------------------ jog liên tục
    def _jog_status(self, text):
        if text != self._jog_text:
            self._jog_text = text
            msg = String()
            msg.data = text
            self._jog_pub.publish(msg)
            if text.startswith('lỗi'):
                self.get_logger().error('Jog: ' + text)

    def _on_jog(self, msg):
        now = time.monotonic()
        if not msg.position:
            with self._lock:
                self._jog_block = False
                if self._jog is not None:
                    self._jog.stop()
            return
        with self._lock:
            if self._jog_block:
                if now - self._jog_msg_t <= float(self.get_parameter('jog_timeout_s').value):
                    self._jog_msg_t = now   # vẫn là lần giữ nút đã lỗi: bỏ qua
                    return
                self._jog_block = False
        if not self.enabled:
            self._jog_status('lỗi: bộ chạy đang TẮT (bấm "Bật robot thật" trên bảng dạy)')
            return
        try:
            target = order_trajectory(list(msg.name), [list(msg.position)])[0]
        except ValueError as e:
            self._jog_status('lỗi: lệnh jog sai: %s' % e)
            return
        # kẹp đích vào giới hạn an toàn: giữ nút tới giới hạn thì robot dừng ở đó
        target = [min(max(v, lo + self.margin), hi - self.margin) for v, lo, hi in zip(target, self.lo, self.hi)]
        cur, age = self._get_cur()
        if cur is None or age > self.fb_timeout:
            self._jog_status('lỗi: chưa có phản hồi vị trí từ robot (CURJNT)')
            return
        gp = self.get_parameter
        with self._lock:
            if self._arm_busy:
                busy = True
            else:
                busy = False
                if self._jog is None:
                    self._jog = JogFollower(lead_deg=float(gp('jog_lead_deg').value),
                                            max_inflight=max(1, min(5, int(gp('jog_max_inflight').value))),
                                            tol_reach_deg=float(gp('tol_reach_deg').value),
                                            min_step_deg=float(gp('jog_min_step_deg').value))
                    self._jog_cur0 = list(cur)
                self._jog.set_target(target, now)
                self._jog_msg_t = now
        if busy:
            self._jog_status('lỗi: đang chạy quỹ đạo khác, chờ xong rồi jog')
        else:
            self._jog_status('active')

    def _jog_step(self, now, cur, age):
        gp = self.get_parameter
        err = None
        with self._lock:
            jf = self._jog
            if jf is None:
                return
            if not self.enabled:
                jf.stop()
            if jf.target is not None and now - self._jog_msg_t > float(gp('jog_timeout_s').value):
                jf.stop()       # người chết tay: bảng dạy ngừng phát
            tgt = None
            if cur is None or age > self.fb_timeout:
                jf.stop()
                if now - self._last_fb > 2.0:
                    err = 'lỗi: mất phản hồi CURJNT > 2 s khi đang jog'
            else:
                jf.on_feedback(cur, now)
                tgt = jf.next_target(cur, now)
                if jf.stalled(now, float(gp('jog_stall_s').value)):
                    moved = linf(cur, self._jog_cur0) > 0.05
                    err = ('lỗi: robot không tới điểm jog trong %.1f s' % float(gp('jog_stall_s').value)
                           if moved or self.mode != 'hw' else
                           'lỗi: đã gửi lệnh jog nhưng robot KHÔNG nhúc nhích: xem pendant (lỗi 15A4?), '
                           'dừng hết task rồi chạy lại MAIN2')
            if err is not None:
                self._jog = None
                self._jog_block = True
            elif jf.idle():
                self._jog = None
        if tgt is not None and err is None:
            self._send(tgt)
        if err is not None:
            self._jog_status(err)
        elif self._jog is None:
            self._jog_status('idle')

    # ------------------------------------------------------------ action chung
    def _cancel_cb(self, _goal_handle):
        return CancelResponse.ACCEPT

    def _arm_goal_cb(self, _goal):
        if not self.enabled:
            self.get_logger().error(
                'Từ chối quỹ đạo vì bộ chạy đang TẮT. Bật: ros2 service call '
                '/rc5_trajectory_executor/enable std_srvs/srv/SetBool "{data: true}"')
            return GoalResponse.REJECT
        with self._lock:
            if self._arm_busy:
                self.get_logger().error('Từ chối quỹ đạo: đang chạy quỹ đạo khác')
                return GoalResponse.REJECT
            if self._jog is not None:
                self.get_logger().error('Từ chối quỹ đạo: đang jog từ bảng dạy')
                return GoalResponse.REJECT
            self._arm_busy = True
        return GoalResponse.ACCEPT

    def _hand_goal_cb(self, _goal):
        with self._lock:
            if self._hand_busy:
                return GoalResponse.REJECT
            self._hand_busy = True
        return GoalResponse.ACCEPT

    # ------------------------------------------------------------ arm
    def _exec_arm(self, gh):
        try:
            return self._run_arm(gh)
        finally:
            with self._lock:
                self._arm_busy = False

    def _send(self, target):
        if self.mode == 'hw':
            msg = String()
            msg.data = build_frame(target, self.eol)
            self._tx_pub.publish(msg)
        else:
            with self._lock:
                self._sim.push(target)

    def _run_arm(self, gh):
        log = self.get_logger()
        res = FollowJointTrajectory.Result()

        def fail(code, text):
            log.error(text)
            res.error_code = code
            res.error_string = text
            gh.abort()
            return res

        traj = gh.request.trajectory
        if not traj.points:
            return fail(INVALID_GOAL, 'quỹ đạo rỗng')
        try:
            path = order_trajectory(list(traj.joint_names), [list(pt.positions) for pt in traj.points])
        except ValueError as e:
            return fail(INVALID_JOINTS, str(e))
        bad = check_limits(path, self.lo, self.hi, self.margin)
        if bad:
            return fail(INVALID_GOAL, 'vượt giới hạn khớp, không chạy: ' + bad)
        cur, age = self._get_cur()
        if cur is None or age > self.fb_timeout:
            return fail(INVALID_GOAL, 'chưa có phản hồi vị trí từ robot (CURJNT)')
        dev = linf(path[0], cur)
        if dev > self.start_tol:
            return fail(INVALID_GOAL, 'robot cách điểm đầu quỹ đạo %.2f° (cho phép %.1f°); lập kế hoạch lại'
                        % (dev, self.start_tol))

        gp = self.get_parameter
        timeout_s = float(gp('timeout_s').value)
        try:
            follower = PathFollower(path, lead_deg=float(gp('max_lead_deg').value),
                                    max_inflight=max(1, min(5, int(gp('max_inflight').value))),
                                    tol_reach_deg=float(gp('tol_reach_deg').value),
                                    min_step_deg=float(gp('min_step_deg').value))
        except ValueError as e:
            return fail(INVALID_GOAL, str(e))

        total = sum(linf(a, b) for a, b in zip(path[:-1], path[1:]))
        log.info('Chạy quỹ đạo: %d điểm, đường đi ~%.1f° (%s), lead %.1f°, tối đa %d điểm chờ'
                 % (len(path), total, self.mode, follower.lead, follower.max_inflight))
        t0 = time.monotonic()
        t_fb = 0.0
        dt = 1.0 / self.rate_hz
        lost_since = None
        cur0 = list(cur)
        moved = False

        while rclpy.ok():
            now = time.monotonic()
            if gh.is_cancel_requested:
                gh.canceled()
                res.error_code = OK
                log.warning('Đã huỷ: ngừng gửi điểm mới (robot vẫn đi nốt <= %d điểm đã gửi)' % len(follower.inflight))
                return res
            if not self.enabled:
                return fail(PATH_TOL, 'bộ chạy bị TẮT khi đang chạy: ngừng gửi điểm mới')
            cur, age = self._get_cur()
            if cur is None or age > self.fb_timeout:
                lost_since = lost_since or now
                if now - lost_since > 2.0:
                    return fail(PATH_TOL, 'mất phản hồi CURJNT > 2 s: dừng gửi điểm')
                time.sleep(dt)
                continue
            lost_since = None

            follower.on_feedback(cur, now)
            tgt = follower.next_target(cur, now)
            if tgt is not None:
                self._send(tgt)
            if follower.done():
                break
            moved = moved or linf(cur, cur0) > 0.05
            if follower.stalled(now, timeout_s):
                if not moved and self.mode == 'hw':
                    return fail(GOAL_TOL, 'đã gửi %d điểm nhưng robot KHÔNG nhúc nhích trong %.1f s: RC5 chưa thực '
                                'hiện lệnh. Xem pendant: có lỗi không (vd 15A4)? MAIN2/TASK02/TASK12/TASK32 còn chạy '
                                'không? Motor ON, chế độ Auto? Cách hồi: dừng hết task, chạy lại MAIN2'
                                % (follower.n_sent, timeout_s))
                return fail(GOAL_TOL, 'robot không tới điểm trong %.1f s (khung bị loại? motor tắt?)' % timeout_s)

            if now - t_fb > 0.1:
                t_fb = now
                fb = FollowJointTrajectory.Feedback()
                fb.header.stamp = self.get_clock().now().to_msg()
                fb.joint_names = list(ARM_JOINTS)
                des = follower.point_at_progress()
                fb.desired.positions = [math.radians(v) for v in des]
                fb.actual.positions = [math.radians(v) for v in cur]
                fb.error.positions = [math.radians(a - b) for a, b in zip(des, cur)]
                gh.publish_feedback(fb)
            time.sleep(dt)
        else:
            return fail(PATH_TOL, 'ROS đang tắt')

        res.error_code = OK
        gh.succeed()
        log.info('Xong: gửi %d điểm trong %.1f s' % (follower.n_sent, time.monotonic() - t0))
        return res

    # ------------------------------------------------------------ hand (kẹp ảo)
    def _exec_hand(self, gh):
        try:
            return self._run_hand(gh)
        finally:
            with self._lock:
                self._hand_busy = False

    def _run_hand(self, gh):
        log = self.get_logger()
        res = FollowJointTrajectory.Result()
        traj = gh.request.trajectory
        names = list(traj.joint_names)
        if GRIPPER_JOINT not in names or not traj.points:
            res.error_code = INVALID_JOINTS
            res.error_string = 'quỹ đạo kẹp phải có %s và ít nhất một điểm' % GRIPPER_JOINT
            log.error(res.error_string)
            gh.abort()
            return res
        k = names.index(GRIPPER_JOINT)
        target = min(max(float(traj.points[-1].positions[k]), self.g_min), self.g_max)
        with self._lock:
            self._g_target = target
        t0 = time.monotonic()
        while rclpy.ok():
            if gh.is_cancel_requested:
                with self._lock:
                    self._g_target = self._g
                gh.canceled()
                return res
            with self._lock:
                err = abs(self._g - target)
            if err < 1e-3:
                break
            if time.monotonic() - t0 > 10.0:
                res.error_code = GOAL_TOL
                res.error_string = 'kẹp ảo không tới đích'
                gh.abort()
                return res
            time.sleep(1.0 / self.rate_hz)
        res.error_code = OK
        gh.succeed()
        return res


def main(args=None):
    rclpy.init(args=args)
    node = Rc5TrajectoryExecutor()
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
