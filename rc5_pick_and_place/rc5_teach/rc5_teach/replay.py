#!/usr/bin/env python3
"""Phát lại chương trình dạy tay (M3) qua MoveIt, dùng cùng bộ chạy và các phép kiểm tra với chuỗi gắp M7.

Cần đang chạy:  ros2 launch rc5_moveit_config real.launch.py [hw:=true port:=/dev/ttyUSB0] [gripper:=st3215]
(robot thật: bật bộ chạy quỹ đạo bằng service enable như mọi khi)

    ros2 run rc5_teach replay --list           # liệt kê chương trình trong ~/rc5_programs
    ros2 run rc5_teach replay demo --dry-run   # chỉ lập kế hoạch, xem trong RViz (Play ở Trajectory Slider)
    ros2 run rc5_teach replay demo             # chạy, hỏi Enter trước mỗi bước
    ros2 run rc5_teach replay demo --yes --loop 3

Điểm "đi tự do" được lập kế hoạch bằng OMPL nên đường đi có thể khác đường bạn jog lúc dạy; chỉ điểm đến
là giống. Đoạn nào cần đi đúng đường thẳng thì dạy bằng lệnh l.
"""
import argparse
import os
import sys
import threading


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('name', nargs='?', help='tên chương trình hoặc đường dẫn file .yaml')
    ap.add_argument('--list', action='store_true', help='liệt kê chương trình đã dạy')
    ap.add_argument('--dry-run', action='store_true')
    ap.add_argument('--yes', action='store_true', help='không hỏi xác nhận trước mỗi bước')
    ap.add_argument('--loop', type=int, default=1, help='số lần phát lại')
    ap.add_argument('--config', default=None, help='cấu hình rc5_pick (an toàn, kẹp, bám đường)')
    args, ros_args = ap.parse_known_args(argv)

    from rc5_teach import program as P

    if args.list or not args.name:
        d = P.default_dir()
        names = sorted(f[:-5] for f in os.listdir(d) if f.endswith('.yaml')) if os.path.isdir(d) else []
        if not names:
            print('Chưa có chương trình nào trong %s. Dạy bằng: ros2 run rc5_teach teach <tên>' % d)
        for n in names:
            try:
                k = len(P.load(os.path.join(d, n + '.yaml'))['steps'])
                print('  %-20s %3d bước' % (n, k))
            except (OSError, ValueError) as e:
                print('  %-20s LỖI: %s' % (n, e))
        return 0 if args.list or names else 1

    path = P.resolve(args.name)
    try:
        prog = P.load(path)
    except (OSError, ValueError) as e:
        print('Không đọc được %s: %s' % (path, e))
        return 1
    if not prog['steps']:
        print('%s chưa có bước nào.' % path)
        return 1

    import rclpy
    from rclpy.executors import MultiThreadedExecutor
    from rclpy.node import Node

    from rc5_pick.moveit_client import MoveItClient
    from rc5_pick.pick_place import default_config, load_config
    from rc5_pick.runner import Runner, StepError

    cfg = load_config(args.config or default_config())
    if prog.get('frame', 'base_link') != cfg['frame']:
        print('Khung của chương trình (%s) khác khung cấu hình (%s)' % (prog.get('frame'), cfg['frame']))
        return 1
    steps = P.to_steps(prog, cfg)
    need_hand = not args.dry_run and any(s.kind == 'gripper' for s in steps)

    rclpy.init(args=ros_args)
    node = Node('rc5_replay')
    client = MoveItClient(node, cfg)
    ex = MultiThreadedExecutor(num_threads=4)
    ex.add_node(node)
    th = threading.Thread(target=ex.spin, daemon=True)
    th.start()
    code = 0
    try:
        print('Chương trình %s: %d bước. Chờ move_group%s...' % (path, len(steps), ', kẹp' if need_hand else ''))
        missing = client.wait_ready(30.0, need_hand=need_hand)
        if missing:
            print('Chưa sẵn sàng: %s. Đã chạy real.launch.py chưa?' % ', '.join(missing))
            return 1
        runner = Runner(client, cfg, dry_run=args.dry_run, confirm=not args.yes)
        for k in range(max(1, args.loop)):
            if args.loop > 1:
                print('=== Lần %d/%d ===' % (k + 1, args.loop))
            runner.run(steps)
        print('Hoàn tất.' if not args.dry_run else 'Dry-run xong: bấm Play ở Trajectory Slider trong RViz.')
    except StepError as e:
        print('DỪNG: %s' % e)
        code = 2
    except KeyboardInterrupt:
        if client.cancel_active():
            print('\nĐã huỷ lệnh đang chạy.')
        print('\nNgắt (Ctrl+C). Dừng khẩn = E-STOP.')
        code = 130
    finally:
        ex.shutdown(timeout_sec=2.0)
        th.join(timeout=2.0)
        node.destroy_node()
        rclpy.try_shutdown()
    return code


if __name__ == '__main__':
    sys.exit(main())
