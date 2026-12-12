#!/usr/bin/env python3
"""Lấy tư thế gắp/đặt bằng cách dạy tay: jog robot thật cho kẹp ôm đúng chỗ vật, rồi đọc TF base_link -> tcp.

Cần TF của robot thật đang chạy (một trong hai):
    ros2 run rc5_driver jog_all   +   ros2 launch rc5_control mirror.launch.py
    ros2 launch rc5_moveit_config real.launch.py hw:=true ...
Rồi:
    ros2 run rc5_pick pose_capture            # in tư thế hiện tại, mỗi giây một lần (Ctrl+C để thoát)
    ros2 run rc5_pick pose_capture --once     # in một lần rồi thoát

Kết quả in dạng dòng YAML để dán vào config/pick_place.yaml (khoá pick: hoặc place:).
Chuỗi gắp luôn hạ kẹp thẳng đứng từ trên xuống; nếu lúc dạy kẹp nghiêng nhiều thì tool cảnh báo.
"""
import argparse
import math
import sys
import time


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--once', action='store_true')
    ap.add_argument('--frame', default='base_link')
    ap.add_argument('--tip', default='tcp')
    args, ros_args = ap.parse_known_args(argv)

    import rclpy
    from rclpy.node import Node
    from rclpy.time import Time
    from tf2_ros import Buffer, TransformListener

    from rc5_pick.geometry import matrix_from_quat, tilt_from_down, wrap_pi, yaw_of

    rclpy.init(args=ros_args)
    node = Node('rc5_pose_capture')
    buf = Buffer()
    TransformListener(buf, node)
    last = 0.0
    t_start = time.monotonic()
    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.1)
            if time.monotonic() - last < 1.0:
                continue
            try:
                t = buf.lookup_transform(args.frame, args.tip, Time())
            except Exception as e:  # chưa có TF
                if time.monotonic() - t_start > 3.0:   # 3 s đầu: bộ đệm TF đang nạp, chờ im lặng
                    print('(chưa có TF %s -> %s: %s; đã chạy jog_all + mirror.launch.py chưa?)'
                          % (args.frame, args.tip, type(e).__name__))
                    last = time.monotonic()
                continue
            last = time.monotonic()
            p, q = t.transform.translation, t.transform.rotation
            R = matrix_from_quat((q.x, q.y, q.z, q.w))
            tilt = math.degrees(tilt_from_down(R))
            yaw = math.degrees(wrap_pi(yaw_of(R)))
            print('{x: %.4f, y: %.4f, z: %.4f, yaw_deg: %.1f}   # nghiêng so với thẳng đứng %.1f°'
                  % (p.x, p.y, p.z, yaw, tilt))
            if tilt > 5.0:
                print('   CẢNH BÁO: kẹp đang nghiêng %.1f°; chuỗi gắp sẽ hạ kẹp thẳng đứng tại cùng điểm (x, y, z)'
                      % tilt)
            if args.once:
                break
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
