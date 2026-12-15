#!/usr/bin/env python3
"""M5: giải T_base_cam từ file mẫu do m5_collect ghi. Không cần ROS.

    python3 m5_solve.py                         # đọc ~/m5_samples.csv, tự chọn cách (A nếu có đủ điểm A)
    python3 m5_solve.py --use C                 # chỉ dùng cách C (tag trên bệ)
    python3 m5_solve.py --use A --out ~/m5_camera_extrinsics.yaml

In ra: sai số từng điểm, RMS, sai số ở các điểm kiểm tra (label=check), và nếu có cả A lẫn C thì so hai kết quả.
Ghi: file YAML dạng camera_extrinsics.yaml (docs/02 §5.1, child_frame camera_fixed_optical_frame) + lệnh static_transform_publisher.
"""
import argparse
import csv
import datetime
import math
import os
import sys

import numpy as np

try:
    from rc5_vision.kabsch import (kabsch, residuals, rms, quat_from_R, rot_angle_deg, solve_pedestal)
except ImportError:  # chạy trực tiếp bằng đường dẫn file
    sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
    from kabsch import (kabsch, residuals, rms, quat_from_R, rot_angle_deg, solve_pedestal)

FIELDS = ['kind', 'label', 'tag_id', 'size', 'cx', 'cy', 'cz', 'qx', 'qy', 'qz', 'qw',
          'bx', 'by', 'bz', 'cam_std_mm', 'recheck_mm', 'time']


def load(path):
    rows = []
    with open(os.path.expanduser(path), newline='') as f:
        for r in csv.DictReader(f):
            if not r.get('kind') or r['kind'].startswith('#'):
                continue
            rows.append(r)
    return rows


def vec(r, keys):
    return np.array([float(r[k]) for k in keys])


def solve_A(rows):
    P = np.array([vec(r, ('cx', 'cy', 'cz')) for r in rows])
    Q = np.array([vec(r, ('bx', 'by', 'bz')) for r in rows])
    R, t = kabsch(P, Q)
    return R, t, residuals(R, t, P, Q)


def solve_C(rows):
    tags = [{'t_cam': vec(r, ('cx', 'cy', 'cz')), 'q_cam': vec(r, ('qx', 'qy', 'qz', 'qw')),
             'size': float(r['size']), 'center_base': vec(r, ('bx', 'by', 'bz')), 'id': r['tag_id']}
            for r in rows]
    R, t, e, yaws, second = solve_pedestal(tags)
    return R, t, e, yaws, second, tags


def check_error(R, t, rows):
    """Sai số ở điểm kiểm tra cách A: camera (qua R, t) so với đầu kẹp chạm."""
    if not rows:
        return np.array([])
    P = np.array([vec(r, ('cx', 'cy', 'cz')) for r in rows])
    Q = np.array([vec(r, ('bx', 'by', 'bz')) for r in rows])
    return residuals(R, t, P, Q)


def mm(x):
    return '%.1f' % (x * 1000.0)


def write_yaml(path, R, t, method, n, rms_m, check_rms_m):
    q = quat_from_R(R)
    path = os.path.expanduser(path)
    with open(path, 'w') as f:
        f.write('# Kết quả M5: tư thế camera trong khung robot (T_base_cam). Sinh bởi m5_solve.py\n')
        f.write('parent_frame: base_link\nchild_frame: camera_fixed_optical_frame   # khung camera cố định (URDF giữ camera_optical_frame cũ dưới link_6)\n')
        f.write('translation: {x: %.5f, y: %.5f, z: %.5f}   # mét\n' % tuple(t))
        f.write('rotation: {x: %.6f, y: %.6f, z: %.6f, w: %.6f}   # quaternion\n' % q)
        f.write('method: %s\nn_samples: %d\nrms_mm: %.2f\n' % (method, n, rms_m * 1000))
        if not math.isnan(check_rms_m):
            f.write('check_rms_mm: %.2f\n' % (check_rms_m * 1000))
        f.write('date: %s\n' % datetime.date.today().isoformat())
    print('\nĐã ghi %s' % path)
    print('Lệnh phát TF tạm (cần vision.yaml frame_id: camera_fixed_optical_frame):')
    print('  ros2 run tf2_ros static_transform_publisher --x %.5f --y %.5f --z %.5f '
          '--qx %.6f --qy %.6f --qz %.6f --qw %.6f --frame-id base_link --child-frame-id camera_fixed_optical_frame'
          % (tuple(t) + q))


def show_pose(name, R, t):
    q = quat_from_R(R)
    print('%s: t = (%s, %s, %s) mm, q = (%.4f, %.4f, %.4f, %.4f), camera cách gốc base_link %s mm'
          % (name, mm(t[0]), mm(t[1]), mm(t[2]), q[0], q[1], q[2], q[3], mm(np.linalg.norm(t))))


def main(argv=None):
    ap = argparse.ArgumentParser(description='M5: giải T_base_cam (Kabsch)')
    ap.add_argument('--csv', default='~/m5_samples.csv')
    ap.add_argument('--use', choices=['auto', 'A', 'C'], default='auto')
    ap.add_argument('--out', default='~/m5_camera_extrinsics.yaml')
    a = ap.parse_args(argv)

    rows = load(a.csv)
    A_cal = [r for r in rows if r['kind'] == 'A' and r['label'] == 'calib']
    A_chk = [r for r in rows if r['kind'] == 'A' and r['label'] == 'check']
    C_rows = [r for r in rows if r['kind'] == 'C']
    print('Đọc %s: A %d điểm hiệu chuẩn + %d điểm kiểm tra, C %d tag' % (a.csv, len(A_cal), len(A_chk), len(C_rows)))

    solA = solC = None
    if len(A_cal) >= 3:
        R, t, e = solve_A(A_cal)
        solA = (R, t)
        print('\n=== Cách A (chạm điểm) ===')
        for r, ei in zip(A_cal, e):
            print('  điểm tag %s lúc %s: sai số %s mm' % (r['tag_id'], r['time'], mm(ei)))
        print('  RMS %s mm, lớn nhất %s mm' % (mm(rms(e)), mm(e.max())))
        show_pose('  T_base_cam (A)', R, t)
        if len(A_cal) < 8:
            print('  ! Mới %d điểm, nên lấy 10–12 điểm.' % len(A_cal))
    if C_rows:
        if len(C_rows) < 2:
            print('\n! Cách C cần ít nhất 2 tag (1 tag không xác định được hướng tag dán).')
        else:
            R, t, e, yaws, second, tags = solve_C(C_rows)
            solC = (R, t)
            print('\n=== Cách C (tag trên bệ) ===')
            for i, g in enumerate(tags):
                ei = e[4 * i:4 * i + 4]
                print('  tag %s (hướng dán %d°): sai số 4 góc %s mm' % (
                    g['id'], yaws[i], ', '.join(mm(x) for x in ei)))
            print('  RMS %s mm (tổ hợp hướng tốt nhì: %s mm, phải lớn hơn hẳn)' % (mm(rms(e)), mm(second)))
            show_pose('  T_base_cam (C)', R, t)

    if solA and solC:
        dt = np.linalg.norm(solA[1] - solC[1])
        da = rot_angle_deg(solA[0], solC[0])
        print('\n=== So A với C ===\n  lệch vị trí camera %s mm, lệch hướng %.2f°' % (mm(dt), da))
        eC = check_error(solC[0], solC[1], A_cal + A_chk)
        print('  dùng kết quả C để đoán các điểm chạm A: RMS %s mm, lớn nhất %s mm' % (mm(rms(eC)), mm(eC.max())))

    use = a.use
    if use == 'auto':
        use = 'A' if solA else ('C' if solC else None)
    sol = {'A': solA, 'C': solC}.get(use)
    if sol is None:
        print('\nChưa đủ dữ liệu để giải (A cần ≥ 3 điểm calib, C cần ≥ 2 tag).')
        return 1
    R, t = sol
    chk = check_error(R, t, A_chk)
    if chk.size:
        print('\n=== Kiểm tra chéo (%d điểm A label=check, kết quả %s) ===' % (chk.size, use))
        for r, ei in zip(A_chk, chk):
            print('  điểm tag %s lúc %s: lệch %s mm' % (r['tag_id'], r['time'], mm(ei)))
        ok = chk.max() <= 0.010
        print('  RMS %s mm, lớn nhất %s mm -> %s (tiêu chí ≤ 10 mm, tốt < 5 mm)' % (
            mm(rms(chk)), mm(chk.max()), 'ĐẠT' if ok else 'CHƯA ĐẠT'))
    if use == 'A':
        n, r_ = len(A_cal), rms(solve_A(A_cal)[2])
    else:
        n, r_ = len(C_rows), rms(solve_C(C_rows)[2])
    write_yaml(a.out, R, t, {'A': 'kabsch_touch', 'C': 'kabsch_pedestal_tags'}[use], n, r_,
               rms(chk) if chk.size else float('nan'))
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
