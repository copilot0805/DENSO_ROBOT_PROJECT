#!/usr/bin/env python3
"""Chuỗi gắp đặt tự động (M7), vật ở tư thế gán cứng trong config/pick_place.yaml.

Cần đang chạy một trong hai:
    ros2 launch rc5_moveit_config real.launch.py [gripper:=st3215]                (robot ảo trong node)
    ros2 launch rc5_moveit_config real.launch.py hw:=true port:=/dev/ttyUSB0 gripper:=st3215   (robot thật)

Rồi ở terminal khác:
    ros2 run rc5_pick pick_place --dry-run      # chỉ lập kế hoạch cả chuỗi, xem trong RViz
    ros2 run rc5_pick pick_place                # chạy thật, hỏi Enter trước mỗi bước
    ros2 run rc5_pick pick_place --yes          # chạy liền không hỏi (chỉ khi đã tin chuỗi)
    ros2 run rc5_pick pick_place --only pick    # chỉ gắp và nhấc lên (giữ vật)
    ros2 run rc5_pick pick_place --cycles 3 --swap   # gắp đặt qua lại 3 lần

Thứ tự một chu kỳ: mở kẹp, về ready, đi tự do tới trên vật, hạ thẳng (giữ hướng kẹp), đóng kẹp,
nhấc thẳng, đi tự do tới trên chỗ đặt, hạ thẳng, mở kẹp, rút thẳng lên, về ready.
"""
import argparse
import os
import sys
import threading

import yaml


def default_config():
    try:
        from ament_index_python.packages import get_package_share_directory
        return os.path.join(get_package_share_directory('rc5_pick'), 'config', 'pick_place.yaml')
    except Exception:
        return os.path.join(os.path.dirname(__file__), '..', 'config', 'pick_place.yaml')


def load_config(path):
    from rc5_pick.sequence import DEFAULTS, merge
    with open(path) as f:
        user = yaml.safe_load(f) or {}
    return merge(DEFAULTS, user)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--config', default=None, help='file YAML (mặc định: share/rc5_pick/config/pick_place.yaml)')
    ap.add_argument('--dry-run', action='store_true', help='chỉ lập kế hoạch, không chạy robot/kẹp')
    ap.add_argument('--yes', action='store_true', help='không hỏi xác nhận trước mỗi bước')
    ap.add_argument('--only', choices=['all', 'pick', 'place'], default='all')
    ap.add_argument('--cycles', type=int, default=1)
    ap.add_argument('--swap', action='store_true', help='chu kỳ chẵn đổi chỗ pick/place (gắp qua lại)')
    args, ros_args = ap.parse_known_args(argv)

    import rclpy
    from rclpy.executors import MultiThreadedExecutor
    from rclpy.node import Node

    from rc5_pick.moveit_client import MoveItClient
    from rc5_pick.runner import Runner, StepError
    from rc5_pick.sequence import build_steps, target

    path = args.config or default_config()
    try:
        cfg = load_config(path)
    except (OSError, yaml.YAMLError) as e:
        print('Không đọc được cấu hình %s: %s' % (path, e))
        return 1
    print('Cấu hình: %s' % path)

    rclpy.init(args=ros_args)
    node = Node('rc5_pick_place')
    client = MoveItClient(node, cfg)
    ex = MultiThreadedExecutor(num_threads=4)
    ex.add_node(node)
    th = threading.Thread(target=ex.spin, daemon=True)
    th.start()
    code = 0
    try:
        print('Chờ move_group, kẹp và /joint_states...')
        missing = client.wait_ready(30.0, need_hand=not args.dry_run)
        if missing:
            print('Chưa sẵn sàng: %s.' % ', '.join(missing))
            if '/hand_controller' in missing:
                print('  /hand_controller: node kẹp chưa chạy. Với gripper:=st3215, xem log của launch: nếu báo '
                      'không mở được cổng thì "usbipd attach" HAT rồi chờ vài giây (node tự thử lại). '
                      'Muốn chạy không cần kẹp thật: bỏ gripper:=st3215 khỏi lệnh launch (kẹp ảo).')
            if len(missing) > ('/hand_controller' in missing):
                print('  Đã chạy "ros2 launch rc5_moveit_config real.launch.py" ở terminal khác chưa?')
            return 1
        pick, place = target(cfg['pick']), target(cfg['place'])
        show = lambda: client.publish_markers(pick, place, float(cfg['approach_dist']))  # noqa: E731
        client.wait_marker_subscriber(2.0)   # chờ RViz kết nối để khối xanh hiện ngay lần đầu
        show()
        node.create_timer(1.0, show)
        if cfg['table'].get('enabled'):
            print('Thêm mặt bàn vào planning scene: %s' % ('OK' if client.add_table() else 'LỖI'))
        runner = Runner(client, cfg, dry_run=args.dry_run, confirm=not args.yes)
        for k in range(max(1, args.cycles)):
            swap = args.swap and k % 2 == 1
            if args.cycles > 1:
                print('=== Chu kỳ %d/%d%s ===' % (k + 1, args.cycles, ' (đổi chỗ)' if swap else ''))
            runner.run(build_steps(cfg, only=args.only, swap=swap))
        print('Hoàn tất.' if not args.dry_run else 'Dry-run xong: xem quỹ đạo trong RViz.')
    except StepError as e:
        print('DỪNG: %s' % e)
        print('Robot giữ nguyên chỗ hiện tại. Sửa cấu hình hoặc tư thế rồi chạy lại.')
        code = 2
    except KeyboardInterrupt:
        if client.cancel_active():
            print('\nĐã huỷ lệnh đang chạy.')
        print('\nNgắt bởi người dùng (Ctrl+C). Điểm đã gửi xuống RC5 (tối đa 3) robot vẫn đi nốt; dừng khẩn = E-STOP.')
        code = 130
    finally:
        ex.shutdown(timeout_sec=2.0)
        th.join(timeout=2.0)
        node.destroy_node()
        rclpy.try_shutdown()
    return code


if __name__ == '__main__':
    sys.exit(main())
