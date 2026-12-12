#!/usr/bin/env python3
"""Dạy tay chương trình cho RC5 (M3): đưa robot tới từng điểm rồi gõ lệnh để ghi lại.

Cần /joint_states của robot thật, một trong hai cách:
  a) jog bằng bàn phím:  ros2 run rc5_driver jog_all   +   ros2 launch rc5_control mirror.launch.py
     (muốn đóng/mở kẹp thật lúc dạy: thêm  ros2 launch rc5_gripper gripper.launch.py)
  b) kéo marker trong RViz rồi Plan & Execute:  ros2 launch rc5_moveit_config real.launch.py hw:=true ... gripper:=st3215

Rồi ở terminal khác:
    ros2 run rc5_teach teach demo            # tạo ~/rc5_programs/demo.yaml
    ros2 run rc5_teach teach demo --append   # dạy thêm vào cuối chương trình đã có

Lệnh (gõ rồi Enter):
    p  (hoặc Enter trống)  thêm điểm ĐI TỰ DO tới cấu hình khớp hiện tại
    l                      thêm điểm ĐI THẲNG tới vị trí tcp hiện tại (giữ hướng kẹp lúc dạy)
    o / c                  thêm bước mở / đóng kẹp (và đóng/mở kẹp thật ngay nếu node kẹp đang chạy)
    w 1.5                  thêm bước chờ 1,5 s
    u                      xoá bước cuối
    ls                     liệt kê các bước
    h                      trợ giúp
    q                      thoát (chương trình đã được lưu sau mỗi lệnh)
Phát lại: ros2 run rc5_teach replay demo
"""
import argparse
import os
import sys
import threading
import time

HELP = __doc__[__doc__.index('Lệnh (gõ rồi Enter):'):__doc__.index('Phát lại:')]


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('name', help='tên chương trình (lưu ở ~/rc5_programs/<tên>.yaml) hoặc đường dẫn file .yaml')
    ap.add_argument('--append', action='store_true', help='dạy tiếp vào cuối file đã có')
    ap.add_argument('--overwrite', action='store_true', help='xoá file cũ cùng tên, dạy lại từ đầu')
    ap.add_argument('--config', default=None, help='cấu hình rc5_pick (để biết giá trị rad mở/đóng kẹp)')
    args, ros_args = ap.parse_known_args(argv)

    from rc5_pick.pick_place import default_config, load_config
    from rc5_teach import program as P

    path = P.resolve(args.name)
    if os.path.exists(path) and not (args.append or args.overwrite):
        print('Đã có %s. Thêm --append để dạy tiếp, hoặc --overwrite để dạy lại từ đầu.' % path)
        return 1
    if args.append and os.path.exists(path):
        try:
            prog = P.load(path)
        except (OSError, ValueError) as e:
            print('Không đọc được %s: %s' % (path, e))
            return 1
    else:
        prog = P.new_program(os.path.splitext(os.path.basename(path))[0])
    cfg = load_config(args.config or default_config())
    g_open, g_close = float(cfg['gripper']['open']), float(cfg['gripper']['close'])

    import rclpy
    from control_msgs.action import FollowJointTrajectory
    from rclpy.action import ActionClient
    from rclpy.executors import MultiThreadedExecutor
    from rclpy.node import Node
    from rclpy.time import Time
    from sensor_msgs.msg import JointState
    from std_msgs.msg import String
    from tf2_ros import Buffer, TransformListener
    from trajectory_msgs.msg import JointTrajectoryPoint

    arm = ['joint_1', 'joint_2', 'joint_3', 'joint_4', 'joint_5', 'joint_6']
    rclpy.init(args=ros_args)
    node = Node('rc5_teach')
    js = {}
    stamp = [0.0]

    def on_js(msg):
        for n, p in zip(msg.name, msg.position):
            js[n] = p
        if any(n in arm for n in msg.name):
            stamp[0] = time.monotonic()

    node.create_subscription(JointState, '/joint_states', on_js, 10)
    tf_buf = Buffer()
    TransformListener(tf_buf, node)
    hand = ActionClient(node, FollowJointTrajectory, '/hand_controller/follow_joint_trajectory')
    cmd_pub = node.create_publisher(String, '/gripper/command', 10)
    ex = MultiThreadedExecutor(num_threads=2)
    ex.add_node(node)
    threading.Thread(target=ex.spin, daemon=True).start()

    def current_arm():
        if time.monotonic() - stamp[0] > 1.0 or not all(n in js for n in arm):
            return None
        return [js[n] for n in arm]

    def wait_future(fut, timeout):
        t0 = time.monotonic()
        while not fut.done() and time.monotonic() - t0 < timeout:
            time.sleep(0.02)
        return fut.result() if fut.done() else None

    def gripper_now(word, rad):
        if hand.server_is_ready():
            goal = FollowJointTrajectory.Goal()
            goal.trajectory.joint_names = ['gripper_gear_right_joint']
            pt = JointTrajectoryPoint()
            pt.positions = [rad]
            pt.time_from_start.sec = 1
            goal.trajectory.points = [pt]
            gh = wait_future(hand.send_goal_async(goal), 5.0)
            if gh is None or not gh.accepted:
                return 'node kẹp từ chối lệnh (đang bận?)'
            res = wait_future(gh.get_result_async(), 10.0)
            return 'kẹp xong' if res is not None and res.result.error_code == 0 else 'kẹp báo lỗi hoặc hết giờ'
        if cmd_pub.get_subscription_count() > 0:
            cmd_pub.publish(String(data=word))
            return 'đã gửi /gripper/command'
        return 'không thấy node kẹp: chỉ ghi vào chương trình'

    def persist(what):
        P.save(prog, path)
        print('  + bước %d: %s   (đã lưu %s)' % (len(prog['steps']), what, path))

    print('Chương trình: %s  (%d bước có sẵn)' % (path, len(prog['steps'])))
    print('Chờ /joint_states...', end='', flush=True)
    t0 = time.monotonic()
    while current_arm() is None and time.monotonic() - t0 < 10.0:
        time.sleep(0.1)
    print(' OK' if current_arm() is not None else
          ' CHƯA CÓ (đã chạy mirror.launch.py hoặc real.launch.py chưa?)')
    print(HELP)
    try:
        while True:
            try:
                line = input('teach> ').strip()
            except EOFError:
                break
            cmd, _, arg = line.partition(' ')
            cmd = cmd.lower()
            if cmd in ('', 'p', 'l'):
                q = current_arm()
                if q is None:
                    print('  Không có /joint_states mới (quá 1 s): chưa ghi.')
                    continue
                if cmd == 'l':
                    try:
                        t = tf_buf.lookup_transform(prog['frame'], 'tcp', Time())
                    except Exception as e:
                        print('  Chưa có TF %s -> tcp (%s): chưa ghi.' % (prog['frame'], type(e).__name__))
                        continue
                    tr, ro = t.transform.translation, t.transform.rotation
                    P.add_line(prog, (tr.x, tr.y, tr.z), (ro.x, ro.y, ro.z, ro.w), q)
                else:
                    P.add_joints(prog, q)
                persist(P.describe(prog['steps'][-1]))
            elif cmd in ('o', 'c'):
                word = 'open' if cmd == 'o' else 'close'
                print('  ' + gripper_now(word, g_open if cmd == 'o' else g_close))
                P.add_gripper(prog, word)
                persist(P.describe(prog['steps'][-1]))
            elif cmd == 'w':
                try:
                    P.add_wait(prog, arg or '1.0')
                except ValueError as e:
                    print('  %s' % e)
                    continue
                persist(P.describe(prog['steps'][-1]))
            elif cmd == 'u':
                if prog['steps']:
                    s = prog['steps'].pop()
                    P.save(prog, path)
                    print('  - đã xoá: %s (còn %d bước)' % (P.describe(s), len(prog['steps'])))
                else:
                    print('  Chương trình đang trống.')
            elif cmd == 'ls':
                for i, s in enumerate(prog['steps'], 1):
                    print('  %2d. %s' % (i, P.describe(s)))
                if not prog['steps']:
                    print('  (trống)')
            elif cmd == 'h':
                print(HELP)
            elif cmd == 'q':
                break
            else:
                print("  Lệnh lạ '%s'. Gõ h để xem trợ giúp." % line)
    except KeyboardInterrupt:
        print()
    finally:
        if os.path.exists(path):
            print('Đã lưu %d bước vào %s. Phát lại: ros2 run rc5_teach replay %s'
                  % (len(prog['steps']), path, args.name))
        else:
            print('Chưa có bước nào, không tạo file.')
        ex.shutdown(timeout_sec=1.0)
        node.destroy_node()
        rclpy.try_shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
