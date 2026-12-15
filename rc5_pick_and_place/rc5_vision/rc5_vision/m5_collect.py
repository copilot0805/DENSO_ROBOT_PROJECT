#!/usr/bin/env python3
"""M5: ghi mẫu hiệu chuẩn camera–robot vào CSV (mặc định ~/m5_samples.csv). Chỉ đọc TF, không gửi lệnh robot.

Cần đang chạy: vision.launch.py (camera + tag_detector, tag_size đúng)
               và real.launch.py (robot_state_publisher phát base_link, tcp, pedestal_corner_*).

Cách A (chạm điểm, cần jog robot bằng bảng dạy):
    python3 m5_collect.py --mode A --tag 0
  Mỗi điểm: robot ra ngoài -> Enter đo tag -> jog đầu kẹp chạm tâm tag -> Enter đọc tcp
            -> robot ra ngoài -> Enter đo lại tag (phát hiện tag bị đẩy lệch).

Cách C (tag trên bệ, robot đứng yên, chạy được cả với robot ảo):
    python3 m5_collect.py --mode C --config m5_pedestal_tags.yaml
"""
import argparse
import csv
import datetime
import os
import sys
import threading
import time

import numpy as np
import rclpy
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.time import Time
from tf2_ros import Buffer, TransformListener

try:
    from rc5_vision.kabsch import quat_mean, R_from_quat, tool_point
except ImportError:
    sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
    from kabsch import quat_mean, R_from_quat, tool_point

FIELDS = ['kind', 'label', 'tag_id', 'size', 'cx', 'cy', 'cz', 'qx', 'qy', 'qz', 'qw',
          'bx', 'by', 'bz', 'cam_std_mm', 'recheck_mm', 'time']


class Collector(Node):
    def __init__(self):
        super().__init__('m5_collect')
        self.buf = Buffer(cache_time=Duration(seconds=10.0))
        self.tfl = TransformListener(self.buf, self)

    def lookup(self, parent, child):
        """Transform mới nhất parent->child: (stamp_s, t[3], q[4]) hoặc None."""
        try:
            tf = self.buf.lookup_transform(parent, child, Time())
        except Exception:
            return None
        tr, ro = tf.transform.translation, tf.transform.rotation
        st = tf.header.stamp.sec + tf.header.stamp.nanosec * 1e-9
        return st, np.array([tr.x, tr.y, tr.z]), np.array([ro.x, ro.y, ro.z, ro.w])

    def now_s(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def sample_tag(self, cam_frame, tag_id, n, timeout=15.0, max_age=1.0):
        """Trung bình n ảnh khác nhau của tag. Trả về (t, q, std_mm) hoặc None.
        cam_frame='auto': khung cha của tag là camera_fixed_optical_frame (mới) hoặc camera_optical_frame (cũ)."""
        child = 'tag_%d' % tag_id
        frames = ['camera_fixed_optical_frame', 'camera_optical_frame'] if cam_frame == 'auto' else [cam_frame]
        seen, ts, qs = set(), [], []
        t_end = time.monotonic() + timeout
        while len(ts) < n and time.monotonic() < t_end:
            r = None
            for fr in frames:
                r = self.lookup(fr, child)
                if r is not None:
                    break
            if r is not None:
                st, t, q = r
                static_tf = st == 0.0
                if (static_tf or self.now_s() - st < max_age) and st not in seen:
                    seen.add(st)
                    ts.append(t)
                    qs.append(q)
            time.sleep(0.02)
        if len(ts) < max(5, n // 3):
            return None
        ts = np.array(ts)
        std_mm = float(np.linalg.norm(ts.std(axis=0)) * 1000)
        return ts.mean(axis=0), np.array(quat_mean(qs)), std_mm, len(ts)

    def sample_tool(self, parent, child, offset, n=5):
        """Trung bình n mẫu TF parent->child. Trả về (gốc khung child, điểm mút = gốc + R·offset) hoặc None."""
        origins, tips = [], []
        for _ in range(n * 10):
            r = self.lookup(parent, child)
            if r is not None:
                _, t, q = r
                origins.append(t)
                tips.append(tool_point(t, q, offset))
                if len(origins) >= n:
                    break
            time.sleep(0.05)
        if not origins:
            return None
        return np.mean(origins, axis=0), np.mean(tips, axis=0)


def append_row(path, row):
    path = os.path.expanduser(path)
    new = not os.path.exists(path)
    with open(path, 'a', newline='') as f:
        w = csv.DictWriter(f, fieldnames=FIELDS)
        if new:
            w.writeheader()
        w.writerow(row)


def fmt(v):
    return '%.6f' % float(v)


def row_from(kind, label, tag_id, size, t, q, b, std_mm, recheck_mm):
    return {'kind': kind, 'label': label, 'tag_id': tag_id, 'size': fmt(size),
            'cx': fmt(t[0]), 'cy': fmt(t[1]), 'cz': fmt(t[2]),
            'qx': fmt(q[0]), 'qy': fmt(q[1]), 'qz': fmt(q[2]), 'qw': fmt(q[3]),
            'bx': fmt(b[0]), 'by': fmt(b[1]), 'bz': fmt(b[2]),
            'cam_std_mm': '%.2f' % std_mm, 'recheck_mm': '' if recheck_mm is None else '%.2f' % recheck_mm,
            'time': datetime.datetime.now().strftime('%H:%M:%S')}


def ask(msg):
    try:
        return input(msg).strip().lower()
    except EOFError:
        return 'q'


def run_A(node, a):
    print('\n=== Cách A: chạm điểm, tag id %d, cạnh %.3f m. File %s ===' % (a.tag, a.size, a.csv))
    print('Điểm chạm = gốc %s + offset (%.1f, %.1f, %.1f) mm theo trục %s.'
          % (a.tool_frame, a.tool_offset[0] * 1000, a.tool_offset[1] * 1000, a.tool_offset[2] * 1000, a.tool_frame))
    print('Mỗi điểm: đặt tag chỗ mới (dán chặt), robot ở ngoài tầm camera.')
    count = 0
    while True:
        k = ask('\n[Enter] điểm hiệu chuẩn mới · [c] điểm KIỂM TRA · [q] thoát: ')
        if k == 'q':
            break
        label = 'check' if k == 'c' else 'calib'
        if ask('  Robot đã ra ngoài, tag đã đặt? [Enter] đo tag: ') == 'q':
            continue
        s = node.sample_tag(a.cam_frame, a.tag, a.n)
        if s is None:
            print('  ! Không thấy tag %d đủ số ảnh. Kiểm tra camera/tag_detector, ánh sáng, che khuất.' % a.tag)
            continue
        t, q, std, cnt = s
        print('  p_cam = (%.1f, %.1f, %.1f) mm, cách camera %.0f mm, dao động %.2f mm (%d ảnh)'
              % (t[0] * 1000, t[1] * 1000, t[2] * 1000, np.linalg.norm(t) * 1000, std, cnt))
        if std > 2.0:
            print('  ! Dao động > 2 mm: tag hoặc camera đang rung, nên đo lại.')
        if ask('  Jog kẹp (đóng, chúc thẳng xuống) chạm tâm tag, xong [Enter] đọc %s, [s] bỏ điểm: ' % a.tool_frame) == 's':
            continue
        r = node.sample_tool(a.base, a.tool_frame, a.tool_offset)
        if r is None:
            print('  ! Không đọc được TF %s -> %s (real.launch.py có chạy không?)' % (a.base, a.tool_frame))
            continue
        origin, b = r
        print('  gốc %s trong %s      = (%.1f, %.1f, %.1f) mm' % ((a.tool_frame, a.base) + tuple(origin * 1000)))
        print('  q (mút ngón trong %s) = (%.1f, %.1f, %.1f) mm' % ((a.base,) + tuple(b * 1000)))
        recheck = None
        if ask('  Nhấc robot ra ngoài tầm camera, [Enter] đo lại tag (kiểm tra tag không bị đẩy), [s] bỏ qua: ') != 's':
            s2 = node.sample_tag(a.cam_frame, a.tag, max(10, a.n // 2))
            if s2 is not None:
                recheck = float(np.linalg.norm(s2[0] - t) * 1000)
                print('  đo lại lệch %.2f mm' % recheck)
                if recheck > 1.5 and ask('  ! Tag có thể đã bị xê dịch. Vẫn giữ điểm? [y/N]: ') != 'y':
                    continue
        append_row(a.csv, row_from('A', label, a.tag, a.size, t, q, b, std, recheck))
        count += 1
        print('  -> đã ghi điểm %s #%d' % (label, count))


def run_C(node, a):
    import yaml
    with open(os.path.expanduser(a.config)) as f:
        cfg = yaml.safe_load(f)
    tags = cfg.get('tags') or []
    print('\n=== Cách C: %d tag trên bệ. File %s ===' % (len(tags), a.csv))
    for g in tags:
        tid, size = int(g['id']), float(g.get('size', a.size))
        corner = str(g['corner'])
        r = node.lookup(a.base, corner)
        if r is None:
            print('! Không có TF %s -> %s (real.launch.py có chạy không? URDF có bệ không?)' % (a.base, corner))
            return
        _, tc, qc = r
        Rc = R_from_quat(qc)
        if np.degrees(np.arccos(np.clip(Rc[2, 2], -1, 1))) > 1.0 or abs(Rc[0, 1]) > 0.02:
            print('  ! Khung %s không song song base_link (pedestal_yaw khác 0?). dx, dy hiểu theo trục của khung góc.' % corner)
        center = tc + Rc @ np.array([float(g['dx']), float(g['dy']), 0.0])
        print('\nTag %d (cạnh %.3f m): tâm trong base_link = (%.1f, %.1f, %.1f) mm (từ %s, dx %.3f, dy %.3f)'
              % (tid, size, center[0] * 1000, center[1] * 1000, center[2] * 1000, corner, g['dx'], g['dy']))
        s = node.sample_tag(a.cam_frame, tid, a.n)
        if s is None:
            print('  ! Không thấy tag %d đủ số ảnh, bỏ qua. (tag_sizes đã khai cạnh %d chưa nếu khác cỡ?)' % (tid, tid))
            continue
        t, q, std, cnt = s
        print('  p_cam = (%.1f, %.1f, %.1f) mm, cách camera %.0f mm, dao động %.2f mm (%d ảnh)'
              % (t[0] * 1000, t[1] * 1000, t[2] * 1000, np.linalg.norm(t) * 1000, std, cnt))
        append_row(a.csv, row_from('C', 'calib', tid, size, t, q, center, std, None))
        print('  -> đã ghi')
    print('\nXong. Giải: python3 m5_solve.py --use C')


def main(argv=None):
    ap = argparse.ArgumentParser(description='M5: ghi mẫu hiệu chuẩn camera-robot')
    ap.add_argument('--mode', choices=['A', 'C'], required=True)
    ap.add_argument('--tag', type=int, default=0, help='cách A: id tag dùng để chạm')
    ap.add_argument('--size', type=float, default=0.05, help='cạnh tag mặc định (m)')
    ap.add_argument('--config', default='', help='cách C: file YAML các tag trên bệ')
    ap.add_argument('--csv', default='~/m5_samples.csv')
    ap.add_argument('--n', type=int, default=30, help='số ảnh lấy trung bình mỗi lần đo tag')
    ap.add_argument('--cam-frame', default='auto', help='khung camera (mặc định tự dò camera_fixed_optical_frame / camera_optical_frame)')
    ap.add_argument('--base', default='base_link')
    ap.add_argument('--tool-frame', '--tcp', dest='tool_frame', default='tcp',
                    help='cách A: khung dụng cụ đọc TF (mặc định tcp)')
    ap.add_argument('--tool-offset', type=float, nargs=3, default=[0.0, 0.0, 0.0], metavar=('X', 'Y', 'Z'),
                    help='cách A: điểm mút ngón trong khung tool-frame (m), mặc định 0 0 0')
    a = ap.parse_args(argv)
    if a.mode == 'C' and not a.config:
        ap.error('--mode C cần --config <file yaml>')

    rclpy.init()
    node = Collector()
    th = threading.Thread(target=rclpy.spin, args=(node,), daemon=True)
    th.start()
    time.sleep(1.0)  # chờ TF đổ về
    try:
        (run_A if a.mode == 'A' else run_C)(node, a)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
