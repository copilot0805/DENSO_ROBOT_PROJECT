#!/usr/bin/env python3
"""Kiểm tra mô hình URDF (RViz/MoveIt) có khớp robot RC5 thật không. Chỉ xét sáu trục J1-J6.

Ở mỗi tư thế, so:
  1. Góc khớp ROS (/joint_states) với góc khớp trên màn hình RC5.
  2. Tâm mặt bích J6 tính từ URDF (TF base_link -> link_6, đúng cái RViz/MoveIt dùng)
     với X, Y, Z trên màn hình RC5 (TOOL0, WORK0: tâm mặt bích trong hệ đế robot).
  3. Hướng mặt bích (RX, RY, RZ).
Bỏ qua kẹp (dùng TOOL0 = mặt bích) và bệ thép (tính từ base_link = mặt dưới đế robot).

Hệ đế của RC5 và base_link có thể xoay khác nhau quanh trục J1 (ví dụ 90 độ) và lệch gốc
theo chiều cao, nên chương trình tự tìm phép xoay quanh J1 + phép dịch khớp nhất rồi mới tính
sai số. Phần sai số còn lại mới là chỗ mô hình khác robot (chiều dài khâu, góc lệch...).

Lệnh:
  record  Chạy cùng hệ thống thật (rc5_moveit_config real.launch.py hw:=true, hoặc
          rc5_control mirror.launch.py). Ở mỗi tư thế: nhấn Enter, chương trình lấy
          /joint_states và TF, bạn gõ X Y Z RX RY RZ đọc trên màn hình RC5. Ghi ra YAML.
  report  Đọc file YAML, in kết quả. Không cần ROS. Chạy lại được với URDF đã sửa (--urdf).
  demo    Thử không cần robot: --source urdf (dữ liệu sinh từ chính URDF, sai số phải ~0)
          hoặc --source denso (robot theo kích thước catalog DENSO, để xem trước).

Ví dụ:
  python3 model_check.py record --moveit
  python3 model_check.py report model_check_20261216_1700.yaml
  python3 model_check.py report data.yaml --urdf rc5_sua.urdf      # thử URDF đã sửa
  python3 model_check.py demo --urdf rc5.urdf --source denso
"""
import argparse
import datetime
import math
import os
import sys
import time
import xml.etree.ElementTree as ET

import numpy as np
import yaml

ARM = [f'joint_{i}' for i in range(1, 7)]
FLANGE_Z = 0.028     # m: mặt bích nằm ở z = 28 mm trong khung link_6 (mesh link_6 cao 0..0.028)

# Ngưỡng: (đạt, dùng được)
TOL_JOINT = (0.05, 0.2)    # độ
TOL_POS = (1.0, 3.0)       # mm
TOL_ORI = (0.2, 0.5)       # độ


# ---------------------------------------------------------------- toán
def rot_x(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[1, 0, 0], [0, c, -s], [0, s, c]])


def rot_y(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])


def rot_z(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])


def rot_axis(axis, a):
    x, y, z = axis
    K = np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]])
    return np.eye(3) + math.sin(a) * K + (1 - math.cos(a)) * K @ K


def rpy_to_R(r, p, y):          # quy ước URDF/ROS
    return rot_z(y) @ rot_y(p) @ rot_x(r)


def quat_to_R(x, y, z, w):
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def R_to_quat(R):
    w = math.sqrt(max(0.0, 1 + R[0, 0] + R[1, 1] + R[2, 2])) / 2
    x = math.copysign(math.sqrt(max(0.0, 1 + R[0, 0] - R[1, 1] - R[2, 2])) / 2, R[2, 1] - R[1, 2])
    y = math.copysign(math.sqrt(max(0.0, 1 - R[0, 0] + R[1, 1] - R[2, 2])) / 2, R[0, 2] - R[2, 0])
    z = math.copysign(math.sqrt(max(0.0, 1 - R[0, 0] - R[1, 1] + R[2, 2])) / 2, R[1, 0] - R[0, 1])
    return [x, y, z, w]


def angle_deg(R):
    return math.degrees(math.acos(max(-1.0, min(1.0, (np.trace(R) - 1) / 2))))


def axis_angle_text(R):
    a = angle_deg(R)
    if a < 0.05:
        return '0° (trùng)'
    w = np.array([R[2, 1] - R[1, 2], R[0, 2] - R[2, 0], R[1, 0] - R[0, 1]])
    if np.linalg.norm(w) < 1e-6:                       # gần 180 độ
        w = np.sqrt(np.clip((np.diag(R) + 1) / 2, 0, None))
        k = int(np.argmax(w))
        w = R[:, k] + np.eye(3)[k]
    w = w / np.linalg.norm(w)
    names = 'xyz'
    k = int(np.argmax(np.abs(w)))
    if a > 179.9 and w[k] < 0:          # 180 độ: chiều trục không quan trọng
        w = -w
    if abs(w[k]) > 0.999:
        return f'{a:.2f}° quanh trục {"-" if w[k] < 0 else ""}{names[k]}'
    return f'{a:.2f}° quanh trục ({w[0]:.3f}, {w[1]:.3f}, {w[2]:.3f})'


def mean_rotation(Rs):
    U, _, Vt = np.linalg.svd(sum(Rs))
    D = np.diag([1, 1, np.sign(np.linalg.det(U @ Vt))])
    return U @ D @ Vt


# Hai cách hiểu RX, RY, RZ của RC5; chương trình thử cả hai, lấy cách khớp hơn.
CONVENTIONS = {
    'zyx': ('R = Rz·Ry·Rx (quay quanh trục cố định X rồi Y rồi Z, giống RPY của ROS)',
            lambda rx, ry, rz: rot_z(rz) @ rot_y(ry) @ rot_x(rx)),
    'xyz': ('R = Rx·Ry·Rz (quay quanh trục cố định Z rồi Y rồi X)',
            lambda rx, ry, rz: rot_x(rx) @ rot_y(ry) @ rot_z(rz)),
}


def rc5_rotation(rx, ry, rz, conv):
    return CONVENTIONS[conv][1](math.radians(rx), math.radians(ry), math.radians(rz))


def R_to_rc5_zyx(R):
    ry = math.asin(max(-1.0, min(1.0, -R[2, 0])))
    rx = math.atan2(R[2, 1], R[2, 2])
    rz = math.atan2(R[1, 0], R[0, 0])
    return [math.degrees(rx), math.degrees(ry), math.degrees(rz)]


# ---------------------------------------------------------------- URDF
class UrdfChain:
    """Động học thuận từ URDF (chỉ chuỗi base -> tip), không cần ROS."""

    def __init__(self, urdf_text, base='base_link', tip='link_6'):
        root = ET.fromstring(urdf_text)
        by_child = {j.find('child').get('link'): j for j in root.findall('joint')}
        chain, link = [], tip
        while link != base:
            if link not in by_child:
                raise ValueError(f'URDF không có chuỗi khớp từ {base} tới {tip}')
            chain.append(by_child[link])
            link = by_child[link].find('parent').get('link')
        self.steps = []
        for j in reversed(chain):
            o = j.find('origin')
            xyz = [float(v) for v in (o.get('xyz', '0 0 0') if o is not None else '0 0 0').split()]
            rpy = [float(v) for v in (o.get('rpy', '0 0 0') if o is not None else '0 0 0').split()]
            T = np.eye(4)
            T[:3, :3] = rpy_to_R(*rpy)
            T[:3, 3] = xyz
            a = j.find('axis')
            axis = np.array([float(v) for v in a.get('xyz').split()]) if a is not None else np.array([1., 0, 0])
            self.steps.append((j.get('name'), j.get('type'), T, axis / np.linalg.norm(axis)))
        self.joint_names = [s[0] for s in self.steps if s[1] in ('revolute', 'continuous', 'prismatic')]

    def fk(self, q_deg):
        """q_deg: dict tên khớp -> độ. Trả về ma trận 4x4 (mét) của tip trong base."""
        T = np.eye(4)
        for name, typ, To, axis in self.steps:
            T = T @ To
            q = q_deg.get(name, 0.0)
            M = np.eye(4)
            if typ in ('revolute', 'continuous'):
                M[:3, :3] = rot_axis(axis, math.radians(q))
            elif typ == 'prismatic':
                M[:3, 3] = axis * q
            T = T @ M
        return T


# Robot theo kích thước catalog DENSO VS-6577 (DH sửa đổi: alpha, a, theta0, d; độ và mm).
# Chỉ dùng trong demo --source denso để xem trước.
DENSO_DHM = [(0, 0, 0, 335), (-90, 75, -90, 0), (0, 365, -90, 0),
             (-90, 90, 0, 405), (90, 0, 0, 0), (-90, 0, 0, 80)]


def fk_denso(q):
    T = np.eye(4)
    for (al, a, th, d), qi in zip(DENSO_DHM, q):
        A = np.eye(4)
        A[:3, :3] = rot_x(math.radians(al))
        B = np.eye(4)
        B[0, 3] = a / 1000
        C = np.eye(4)
        C[:3, :3] = rot_z(math.radians(th + qi))
        D = np.eye(4)
        D[2, 3] = d / 1000
        T = T @ A @ B @ C @ D
    return T          # khung mặt bích, mét


# ---------------------------------------------------------------- phân tích
def fit_yaw_translation(P, Q):
    """Tìm yaw quanh z và t sao cho Rz(yaw)·P + t ≈ Q (Nx3, mm)."""
    cp, cq = P.mean(0), Q.mean(0)
    A, B = P - cp, Q - cq
    s = np.sum(A[:, 0] * B[:, 1] - A[:, 1] * B[:, 0])
    c = np.sum(A[:, 0] * B[:, 0] + A[:, 1] * B[:, 1])
    yaw = math.atan2(s, c)
    return yaw, cq - rot_z(yaw) @ cp


def fit_flange_offset(P0, Rs, Q, yaw, iters=6):
    """Ước lượng điểm mặt bích s (mm, trong khung tip) và t, yaw từ dữ liệu."""
    s = np.zeros(3)
    t = np.zeros(3)
    cond = float('inf')
    for _ in range(iters):
        Rz = rot_z(yaw)
        A = np.vstack([np.hstack([Rz @ R, np.eye(3)]) for R in Rs])
        b = np.concatenate([q - Rz @ p for p, q in zip(P0, Q)])
        sv = np.linalg.svd(A, compute_uv=False)
        cond = sv[0] / max(sv[-1], 1e-12)
        x = np.linalg.lstsq(A, b, rcond=None)[0]
        s, t = x[:3], x[3:]
        yaw, _ = fit_yaw_translation(np.array([p + R @ s for p, R in zip(P0, Rs)]), Q)
    return s, t, yaw, cond


def grade(v, tol):
    return 'ĐẠT' if v <= tol[0] else ('DÙNG ĐƯỢC' if v <= tol[1] else 'CẦN XEM LẠI')


def rms(x):
    x = np.asarray(x, float)
    return float(np.sqrt(np.mean(x ** 2))) if len(x) else float('nan')


def load_urdf_for(path_yaml, meta, urdf_arg):
    if urdf_arg:
        return open(urdf_arg, encoding='utf-8').read(), urdf_arg
    f = meta.get('urdf_file')
    if f:
        p = f if os.path.isabs(f) else os.path.join(os.path.dirname(os.path.abspath(path_yaml)), f)
        if os.path.exists(p):
            return open(p, encoding='utf-8').read(), p
    return None, None


def report(path, urdf=None, flange_z=None, base_yaw_deg=None, base_xyz=None, out=print):
    data = yaml.safe_load(open(path, encoding='utf-8'))
    meta = data.get('meta', {})
    base, tip = meta.get('base', 'base_link'), meta.get('tip', 'link_6')
    fz = FLANGE_Z if flange_z is None else flange_z
    samples = [s for s in data.get('samples', []) if s.get('ros_joints_deg')]
    text, upath = load_urdf_for(path, meta, urdf)
    chain = UrdfChain(text, base, tip) if text else None

    out(f'File: {path}   ({len(samples)} tư thế)')
    out(f'Mô hình: {upath or "pose TF lúc ghi (không có file URDF)"}   khung {base} -> {tip}, '
        f'mặt bích ở z = {fz * 1000:.1f} mm trong {tip}')

    # Pose mô hình cho từng mẫu
    T_model, tf_dev = [], []
    for s in samples:
        tf = s.get('tf_pose')
        T_tf = None
        if tf:
            T_tf = np.eye(4)
            T_tf[:3, :3] = quat_to_R(*tf['quat_xyzw'])
            T_tf[:3, 3] = tf['xyz_m']
        if chain:
            T = chain.fk(dict(zip(ARM, s['ros_joints_deg'])))
            if T_tf is not None:
                tf_dev.append((np.linalg.norm(T[:3, 3] - T_tf[:3, 3]) * 1000, angle_deg(T[:3, :3].T @ T_tf[:3, :3])))
        elif T_tf is not None:
            T = T_tf
        else:
            raise SystemExit('Thiếu cả URDF lẫn tf_pose, không tính được.')
        T_model.append(T)
    if tf_dev:
        dp, da = max(d[0] for d in tf_dev), max(d[1] for d in tf_dev)
        note = 'cùng mô hình với RViz lúc ghi' if dp < 0.01 and da < 0.001 else 'KHÁC mô hình lúc ghi (URDF đã sửa?)'
        out(f'URDF so với TF lúc ghi: lệch tối đa {dp:.3f} mm, {da:.4f}° -> {note}')
    mv = [(s, T) for s, T in zip(samples, T_model) if s.get('moveit_pose') and s.get('tf_pose')]
    if mv:
        dmax = 0.0
        for s, _ in mv:
            a, b = s['moveit_pose'], s['tf_pose']
            dmax = max(dmax, np.linalg.norm(np.subtract(a['xyz_m'], b['xyz_m'])) * 1000)
        out(f'MoveIt /compute_fk so với TF (RViz): lệch tối đa {dmax:.3f} mm '
            f'-> {"MoveIt và RViz dùng cùng mô hình" if dmax < 0.01 else "KHÁC NHAU, kiểm tra robot_description"}')

    # 1. Góc khớp
    out('\n== 1. Góc khớp: ROS (/joint_states) so với màn hình RC5 ==')
    jrows = [s for s in samples if s.get('rc5_joints_deg')]
    if jrows:
        worst = 0.0
        for s in jrows:
            d = np.subtract(s['ros_joints_deg'], s['rc5_joints_deg'])
            worst = max(worst, float(np.max(np.abs(d))))
            out(f'  #{s["id"]:<3}' + ' '.join(f'{v:+7.3f}' for v in d))
        out(f'  Lệch lớn nhất {worst:.3f}° -> {grade(worst, TOL_JOINT)} (ngưỡng {TOL_JOINT[0]}°)')
    else:
        out('  (không nhập góc khớp RC5, bỏ qua)')

    rows = [(s, T) for s, T in zip(samples, T_model) if s.get('rc5_pose')]
    if len(rows) < 3:
        out(f'\nChỉ có {len(rows)} tư thế có số liệu RC5; cần ít nhất 3 (nên 6-10) để so vị trí.')
        return
    Q = np.array([r[0]['rc5_pose'][:3] for r in rows], float)
    P0 = np.array([T[:3, 3] * 1000 for _, T in rows])
    Rm = [T[:3, :3] for _, T in rows]
    P = np.array([p + R @ np.array([0, 0, fz * 1000]) for p, R in zip(P0, Rm)])
    qs = np.array([r[0]['ros_joints_deg'] for r in rows])

    span = qs.max(0) - qs.min(0)
    weak = [ARM[i].replace('joint_', 'J') for i in (0, 1, 2, 4) if span[i] < 30]
    if len(rows) < 6 or weak:
        out('\nLưu ý: nên có ≥ 6 tư thế và mỗi khớp J1, J2, J3, J5 thay đổi ≥ 30°'
            + (f' (đang ít: {", ".join(weak)})' if weak else '') + '.')

    # 2. Gắn hệ đế
    out('\n== 2. Gắn hệ đế: base_link -> hệ đế RC5 (xoay quanh J1 + dịch) ==')
    if base_yaw_deg is not None:
        yaw = math.radians(base_yaw_deg)
        t = np.array(base_xyz if base_xyz is not None else [0, 0, 0], float)
        out(f'  Dùng giá trị cho trước: xoay {base_yaw_deg:+.2f}°, dịch {t.round(2).tolist()} mm')
    else:
        yaw, t = fit_yaw_translation(P, Q)
        out(f'  Khớp nhất: xoay {math.degrees(yaw):+.2f}° quanh J1, dịch ({t[0]:+.2f}, {t[1]:+.2f}, {t[2]:+.2f}) mm')
        out('  Mong đợi: góc xoay là bội của 90°, dịch X, Y ≈ 0. dZ khác 0 là do gốc đế RC5 và base_link '
            'đặt ở độ cao khác nhau, hoặc chiều cao trục J2 trong URDF lệch.')
    Rz = rot_z(yaw)

    # 3. Vị trí mặt bích
    out('\n== 3. Tâm mặt bích J6 (hệ đế RC5, mm) ==')
    out('  #    J1     J2     J3     J4     J5     J6   |    dX     dY     dZ    |d|')
    errs = []
    for (s, _), p, q, j in zip(rows, P, Q, qs):
        d = Rz @ p + t - q
        errs.append(np.linalg.norm(d))
        out(f'  #{s["id"]:<3}' + ''.join(f'{v:6.1f} ' for v in j) + f'| {d[0]:+6.2f} {d[1]:+6.2f} {d[2]:+6.2f} {errs[-1]:6.2f}')
    pos_rms, pos_max = rms(errs), max(errs)
    out(f'  RMS {pos_rms:.2f} mm, lớn nhất {pos_max:.2f} mm -> {grade(pos_max, TOL_POS)} '
        f'(đạt ≤ {TOL_POS[0]} mm, dùng được ≤ {TOL_POS[1]} mm)')

    # 4. Hướng mặt bích
    out('\n== 4. Hướng mặt bích ==')
    res = {}
    for conv in CONVENTIONS:
        Rr = [rc5_rotation(*r[0]['rc5_pose'][3:6], conv) for r in rows]
        Ci = [(Rz @ R).T @ R2 for R, R2 in zip(Rm, Rr)]
        C = mean_rotation(Ci)
        e = [angle_deg(C.T @ c) for c in Ci]
        res[conv] = (rms(e), max(e), C, e)
    best = min(res, key=lambda k: res[k][0])
    o_rms, o_max, C, e = res[best]
    for conv in CONVENTIONS:
        out(f'  {CONVENTIONS[conv][0]}: sai số RMS {res[conv][0]:.3f}°' + ('   <- khớp hơn' if conv == best else ''))
    out(f'  Lệch cố định giữa khung {tip} và TOOL0 của RC5: {axis_angle_text(C)} '
        '(chỉ là quy ước đặt khung, không phải lỗi)')
    out('  Sai số theo tư thế: ' + ', '.join(f'#{r[0]["id"]} {v:.2f}°' for r, v in zip(rows, e)))
    out(f'  RMS {o_rms:.3f}°, lớn nhất {o_max:.3f}° -> {grade(o_max, TOL_ORI)} '
        f'(đạt ≤ {TOL_ORI[0]}°, dùng được ≤ {TOL_ORI[1]}°)')

    # 5. Chẩn đoán: điểm mặt bích theo dữ liệu
    out('\n== 5. Chẩn đoán thêm ==')
    s_est, t_est, yaw_est, cond = fit_flange_offset(P0, Rm, Q, yaw)
    if cond < 1e4 and len(rows) >= 4:
        e2 = [np.linalg.norm(rot_z(yaw_est) @ (p + R @ s_est) + t_est - q) for p, R, q in zip(P0, Rm, Q)]
        out(f'  Điểm khớp nhất với tâm mặt bích RC5, trong khung {tip}: '
            f'({s_est[0]:+.2f}, {s_est[1]:+.2f}, {s_est[2]:+.2f}) mm (mô hình giả định (0, 0, {fz * 1000:.1f}))')
        out(f'  Nếu dùng điểm này: sai số vị trí RMS {rms(e2):.2f} mm, lớn nhất {max(e2):.2f} mm')
        if rms(e2) < 0.5 * pos_rms:
            out('  -> Sai số chủ yếu do điểm mặt bích đặt sai trong khung link_6, còn chuỗi J1-J6 ổn.')
    else:
        out('  Hướng mặt bích giữa các tư thế chưa đủ khác nhau để ước lượng điểm mặt bích (đổi J4, J5, J6 nhiều hơn).')
    if pos_max > TOL_POS[1]:
        out('  Sai số vị trí lớn và đổi theo tư thế: kiểm tra chiều dài các khâu trong rc5.xacro '
            '(origin của joint_1 ... joint_6) so với kích thước robot.')

    out('\n== Kết luận ==')
    out(f'  Vị trí mặt bích: {grade(pos_max, TOL_POS)} (lớn nhất {pos_max:.2f} mm)')
    out(f'  Hướng mặt bích:  {grade(o_max, TOL_ORI)} (lớn nhất {o_max:.3f}°)')
    return {'pos_rms': pos_rms, 'pos_max': pos_max, 'ori_rms': o_rms, 'ori_max': o_max,
            'yaw_deg': math.degrees(yaw), 't': t.tolist(), 'conv': best, 'C': C}


# ---------------------------------------------------------------- ghi file
def save_yaml(path, data):
    tmp = path + '.tmp'
    with open(tmp, 'w', encoding='utf-8') as f:
        yaml.safe_dump(data, f, allow_unicode=True, sort_keys=False, default_flow_style=None)
    os.replace(tmp, path)


def parse_numbers(line, n):
    vals = [float(v) for v in line.replace(',', ' ').replace(';', ' ').split()]
    if len(vals) != n:
        raise ValueError(f'cần {n} số, nhận {len(vals)}')
    return vals


# ---------------------------------------------------------------- record (cần ROS 2)
def cmd_record(args):
    import threading
    from collections import deque

    import rclpy
    import tf2_ros
    from rclpy.duration import Duration
    from rclpy.executors import MultiThreadedExecutor
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    from rclpy.time import Time
    from sensor_msgs.msg import JointState
    from std_msgs.msg import String

    rclpy.init()
    node = Node('model_check')
    js = deque(maxlen=2000)
    urdf = {'text': None}

    def on_js(msg):
        if all(n in msg.name for n in ARM):
            js.append((time.monotonic(), [math.degrees(msg.position[msg.name.index(n)]) for n in ARM]))

    node.create_subscription(JointState, '/joint_states', on_js, 50)
    latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
    node.create_subscription(String, '/robot_description', lambda m: urdf.__setitem__('text', m.data), latched)
    buf = tf2_ros.Buffer()
    listener = tf2_ros.TransformListener(buf, node)  # noqa: F841 (giữ tham chiếu)
    fk_cli = None
    if args.moveit:
        from moveit_msgs.srv import GetPositionFK
        fk_cli = node.create_client(GetPositionFK, '/compute_fk')
    ex = MultiThreadedExecutor()
    ex.add_node(node)
    threading.Thread(target=ex.spin, daemon=True).start()

    out = args.out or datetime.datetime.now().strftime('model_check_%Y%m%d_%H%M.yaml')
    data = {'meta': {'created': datetime.datetime.now().isoformat(timespec='seconds'),
                     'base': args.base, 'tip': args.tip, 'urdf_file': None,
                     'rc5_pose_note': 'X Y Z (mm) RX RY RZ (độ) đọc trên RC5, TOOL0, WORK0'},
            'samples': []}
    if os.path.exists(out):
        data = yaml.safe_load(open(out, encoding='utf-8'))
        print(f'Ghi tiếp vào {out} (đã có {len(data["samples"])} tư thế)')

    time.sleep(2.0)
    if urdf['text']:
        upath = os.path.splitext(out)[0] + '.urdf'
        open(upath, 'w', encoding='utf-8').write(urdf['text'])
        data['meta']['urdf_file'] = os.path.basename(upath)
        print(f'Đã lưu mô hình đang dùng (/robot_description) vào {upath}')
    else:
        print('Chưa nhận /robot_description: báo cáo sẽ dùng pose TF ghi lúc đo.')
    if fk_cli is not None and not fk_cli.wait_for_service(timeout_sec=2.0):
        print('Không thấy /compute_fk (move_group chưa chạy?): bỏ qua phần so MoveIt.')
        fk_cli = None

    print('\nĐưa robot tới từng tư thế (nên 6-10 tư thế, đổi cả 6 khớp, J2, J3, J5 đổi nhiều).')
    print('Trên RC5 dùng TOOL0 và WORK0. Robot phải đứng yên khi nhấn Enter.')
    while True:
        k = len(data['samples']) + 1
        cmd = input(f'\n[Tư thế #{k}] Enter để đo, q để kết thúc: ').strip().lower()
        if cmd == 'q':
            break
        t0 = time.monotonic()
        time.sleep(args.window)
        win = [q for t, q in list(js) if t >= t0]
        if len(win) < 3:
            print('  Không nhận được /joint_states. Hệ thống đã chạy chưa?')
            continue
        arr = np.array(win)
        spread = float(np.max(arr.max(0) - arr.min(0)))
        if spread > 0.05:
            print(f'  Góc khớp còn thay đổi {spread:.3f}° trong {args.window} s: robot chưa đứng yên, đo lại.')
            continue
        qm = arr.mean(0)
        try:
            tr = buf.lookup_transform(args.base, args.tip, Time(), timeout=Duration(seconds=1.0))
        except Exception as e:  # noqa: BLE001
            print(f'  Không lấy được TF {args.base} -> {args.tip}: {e}')
            continue
        p, r = tr.transform.translation, tr.transform.rotation
        sample = {'id': k, 'stamp': datetime.datetime.now().isoformat(timespec='seconds'),
                  'ros_joints_deg': [round(float(v), 4) for v in qm],
                  'ros_joints_spread_deg': round(spread, 4),
                  'tf_pose': {'xyz_m': [p.x, p.y, p.z], 'quat_xyzw': [r.x, r.y, r.z, r.w]},
                  'moveit_pose': None, 'rc5_joints_deg': None, 'rc5_pose': None}
        if fk_cli is not None:
            from moveit_msgs.srv import GetPositionFK
            req = GetPositionFK.Request()
            req.header.frame_id = args.base
            req.fk_link_names = [args.tip]
            req.robot_state.joint_state.name = ARM
            req.robot_state.joint_state.position = [math.radians(v) for v in qm]
            fut = fk_cli.call_async(req)
            t1 = time.monotonic()
            while not fut.done() and time.monotonic() - t1 < 2.0:
                time.sleep(0.02)
            if fut.done() and fut.result() and fut.result().pose_stamped:
                ps = fut.result().pose_stamped[0].pose
                sample['moveit_pose'] = {'xyz_m': [ps.position.x, ps.position.y, ps.position.z],
                                         'quat_xyzw': [ps.orientation.x, ps.orientation.y,
                                                       ps.orientation.z, ps.orientation.w]}
        T = np.eye(4)
        T[:3, :3] = quat_to_R(r.x, r.y, r.z, r.w)
        T[:3, 3] = [p.x, p.y, p.z]
        fl = T[:3, 3] + T[:3, :3] @ np.array([0, 0, FLANGE_Z if args.flange_z is None else args.flange_z])
        print('  ROS  J1..J6: ' + ' '.join(f'{v:8.2f}' for v in qm))
        print(f'  Mô hình: tâm mặt bích trong {args.base} = ({fl[0] * 1000:.1f}, {fl[1] * 1000:.1f}, {fl[2] * 1000:.1f}) mm')
        while True:
            line = input('  Gõ X Y Z RX RY RZ trên RC5 (dấu chấm thập phân; Enter = nhập sau trong file): ').strip()
            if not line:
                break
            try:
                sample['rc5_pose'] = parse_numbers(line, 6)
                break
            except ValueError as e:
                print(f'  {e}, gõ lại.')
        while True:
            line = input('  Gõ J1..J6 trên RC5 (Enter để bỏ qua): ').strip()
            if not line:
                break
            try:
                sample['rc5_joints_deg'] = parse_numbers(line, 6)
                break
            except ValueError as e:
                print(f'  {e}, gõ lại.')
        data['samples'].append(sample)
        save_yaml(out, data)
        print(f'  Đã lưu vào {out}')

    ex.shutdown()
    node.destroy_node()
    rclpy.shutdown()
    print()
    if data['samples']:
        report(out, flange_z=args.flange_z)


# ---------------------------------------------------------------- demo (không cần ROS)
DEMO_POSES = [
    (0, 0, 90, 0, 0, 0), (30, 20, 70, 0, 45, 0), (-30, 35, 60, 45, -30, 90),
    (45, -10, 110, -60, 60, -45), (-60, 15, 95, 90, 30, 180), (15, 40, 40, -30, -60, 30),
    (-15, -20, 120, 120, 75, -90), (60, 25, 80, -90, -45, 60),
]


def cmd_demo(args):
    text = open(args.urdf, encoding='utf-8').read()
    chain = UrdfChain(text, 'base_link', 'link_6')
    rng = np.random.default_rng(1)
    yaw, t = math.radians(args.yaw), np.array([0.0, 0.0, args.dz])
    Ctool = rot_z(math.radians(180))          # khung TOOL0 giả định xoay 180° so với khung mô hình
    samples = []
    for i, q in enumerate(DEMO_POSES, 1):
        T = chain.fk(dict(zip(ARM, q)))
        if args.source == 'urdf':        # "robot thật" = chính URDF, đặt lệch đế (yaw, dz) và TOOL0 xoay 180°
            p = T[:3, 3] * 1000 + T[:3, :3] @ np.array([0, 0, FLANGE_Z * 1000])
            pr, Rr = rot_z(yaw) @ p + t, rot_z(yaw) @ T[:3, :3] @ Ctool
        else:                            # "robot thật" = kích thước catalog DENSO, số đọc ở hệ đế RC5
            Td = fk_denso(q)
            pr, Rr = Td[:3, 3] * 1000 + t, Td[:3, :3]
        v = rng.normal(size=3)
        pr = pr + rng.normal(0, 0.01, 3)
        Rr = Rr @ rot_axis(v / np.linalg.norm(v), math.radians(rng.normal(0, 0.003)))
        rx, ry, rz = R_to_rc5_zyx(Rr)
        samples.append({'id': i, 'ros_joints_deg': list(map(float, q)),
                        'tf_pose': {'xyz_m': T[:3, 3].tolist(), 'quat_xyzw': R_to_quat(T[:3, :3])},
                        'moveit_pose': None, 'rc5_joints_deg': list(map(float, q)),
                        'rc5_pose': [round(float(v), 2) for v in (*pr, rx, ry, rz)]})
    out = args.out or f'demo_{args.source}.yaml'
    upath = os.path.splitext(out)[0] + '.urdf'
    open(upath, 'w', encoding='utf-8').write(text)
    save_yaml(out, {'meta': {'created': datetime.datetime.now().isoformat(timespec='seconds'),
                             'base': 'base_link', 'tip': 'link_6', 'urdf_file': os.path.basename(upath),
                             'note': f'dữ liệu giả, nguồn {args.source}'}, 'samples': samples})
    print(f'Dữ liệu giả ({args.source}) -> {out}\n')
    return report(out)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest='cmd', required=True)
    r = sub.add_parser('record', help='ghi mẫu từ robot thật (cần ROS 2)')
    r.add_argument('--out', help='file YAML (mặc định model_check_<ngày giờ>.yaml; có sẵn thì ghi tiếp)')
    r.add_argument('--base', default='base_link')
    r.add_argument('--tip', default='link_6')
    r.add_argument('--window', type=float, default=0.5, help='thời gian lấy trung bình /joint_states (s)')
    r.add_argument('--moveit', action='store_true', help='so thêm /compute_fk của MoveIt')
    r.add_argument('--flange-z', type=float, default=None, help=f'mặt bích trong khung tip (m), mặc định {FLANGE_Z}')
    p = sub.add_parser('report', help='in kết quả từ file YAML')
    p.add_argument('yaml')
    p.add_argument('--urdf', help='dùng URDF này thay cho file lưu lúc ghi')
    p.add_argument('--flange-z', type=float, default=None)
    p.add_argument('--base-yaw-deg', type=float, default=None, help='cố định góc xoay đế thay vì tự tìm')
    p.add_argument('--base-xyz', type=float, nargs=3, default=None, help='cố định phép dịch đế (mm)')
    d = sub.add_parser('demo', help='thử với dữ liệu giả, không cần robot')
    d.add_argument('--urdf', required=True, help='URDF đã xacro (ví dụ: xacro rc5.xacro > rc5.urdf)')
    d.add_argument('--source', choices=['urdf', 'denso'], default='urdf')
    d.add_argument('--yaw', type=float, default=-90.0, help='góc xoay đế giả định (độ)')
    d.add_argument('--dz', type=float, default=0.0, help='lệch gốc đế theo z giả định (mm)')
    d.add_argument('--out')
    a = ap.parse_args()
    if a.cmd == 'record':
        cmd_record(a)
    elif a.cmd == 'report':
        report(a.yaml, urdf=a.urdf, flange_z=a.flange_z, base_yaw_deg=a.base_yaw_deg, base_xyz=a.base_xyz)
    else:
        cmd_demo(a)


if __name__ == '__main__':
    sys.exit(main())
