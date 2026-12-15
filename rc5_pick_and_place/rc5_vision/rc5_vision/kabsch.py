"""M5: khớp hai đám điểm bằng Kabsch (SVD), hàm thuần, không phụ thuộc ROS.

Bài toán: có N cặp điểm p_i (khung camera) và q_i (khung base_link), tìm R, t sao cho
    tổng ||R·p_i + t − q_i||²  nhỏ nhất,   R là ma trận quay (det R = +1).
Kết quả T_base_cam = [R | t].

Dùng cho cách A (tâm tag ↔ đầu kẹp chạm tâm tag) và cách C (4 góc tag trên bệ ↔ vị trí đo bằng thước).
"""
import itertools
import math

import numpy as np


def kabsch(P, Q):
    """P, Q: mảng N×3 (N ≥ 3, không thẳng hàng). Trả về (R 3×3, t 3)."""
    P = np.asarray(P, dtype=float).reshape(-1, 3)
    Q = np.asarray(Q, dtype=float).reshape(-1, 3)
    if len(P) != len(Q) or len(P) < 3:
        raise ValueError('Cần ít nhất 3 cặp điểm, số điểm hai bên phải bằng nhau')
    pm, qm = P.mean(axis=0), Q.mean(axis=0)
    Pc, Qc = P - pm, Q - qm
    s = np.linalg.svd(Pc, compute_uv=False)
    if s[1] < 1e-3 * max(s[0], 1e-12):
        raise ValueError('Các điểm gần như thẳng hàng, không xác định được phép quay')
    H = Pc.T @ Qc
    U, _, Vt = np.linalg.svd(H)
    d = 1.0 if np.linalg.det(Vt.T @ U.T) > 0 else -1.0
    R = Vt.T @ np.diag([1.0, 1.0, d]) @ U.T
    t = qm - R @ pm
    return R, t


def apply(R, t, P):
    return (np.asarray(P, dtype=float).reshape(-1, 3) @ np.asarray(R).T) + np.asarray(t).reshape(3)


def residuals(R, t, P, Q):
    """Sai số từng điểm ||R·p + t − q|| (mét)."""
    return np.linalg.norm(apply(R, t, P) - np.asarray(Q, dtype=float).reshape(-1, 3), axis=1)


def rms(e):
    e = np.asarray(e, dtype=float)
    return float(np.sqrt(np.mean(e ** 2))) if e.size else float('nan')


def quat_from_R(R):
    """Ma trận quay -> quaternion (x, y, z, w), w ≥ 0."""
    R = np.asarray(R, dtype=float)
    tr = R[0, 0] + R[1, 1] + R[2, 2]
    if tr > 0:
        s = math.sqrt(tr + 1.0) * 2
        q = [(R[2, 1] - R[1, 2]) / s, (R[0, 2] - R[2, 0]) / s, (R[1, 0] - R[0, 1]) / s, 0.25 * s]
    elif R[0, 0] > R[1, 1] and R[0, 0] > R[2, 2]:
        s = math.sqrt(1.0 + R[0, 0] - R[1, 1] - R[2, 2]) * 2
        q = [0.25 * s, (R[0, 1] + R[1, 0]) / s, (R[0, 2] + R[2, 0]) / s, (R[2, 1] - R[1, 2]) / s]
    elif R[1, 1] > R[2, 2]:
        s = math.sqrt(1.0 + R[1, 1] - R[0, 0] - R[2, 2]) * 2
        q = [(R[0, 1] + R[1, 0]) / s, 0.25 * s, (R[1, 2] + R[2, 1]) / s, (R[0, 2] - R[2, 0]) / s]
    else:
        s = math.sqrt(1.0 + R[2, 2] - R[0, 0] - R[1, 1]) * 2
        q = [(R[0, 2] + R[2, 0]) / s, (R[1, 2] + R[2, 1]) / s, 0.25 * s, (R[1, 0] - R[0, 1]) / s]
    q = np.array(q) / np.linalg.norm(q)
    return tuple(-q if q[3] < 0 else q)


def R_from_quat(q):
    x, y, z, w = (float(v) for v in q)
    n = math.sqrt(x * x + y * y + z * z + w * w)
    x, y, z, w = x / n, y / n, z / n, w / n
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


def tool_point(t, q, offset):
    """Điểm có toạ độ offset (khung tool) đổi sang khung cha: t + R(q)·offset.
    t, q: tư thế khung tool trong khung cha (vị trí, quaternion x y z w)."""
    return np.asarray(t, dtype=float).reshape(3) + R_from_quat(q) @ np.asarray(offset, dtype=float).reshape(3)


def quat_mean(qs):
    """Trung bình nhiều quaternion gần nhau (đổi dấu cho cùng phía rồi cộng, chuẩn hoá)."""
    qs = np.asarray(qs, dtype=float).reshape(-1, 4)
    ref = qs[0]
    acc = np.zeros(4)
    for q in qs:
        acc += q if np.dot(q, ref) >= 0 else -q
    acc /= np.linalg.norm(acc)
    return tuple(-acc if acc[3] < 0 else acc)


def rot_angle_deg(R1, R2):
    """Góc (độ) giữa hai phép quay."""
    c = (np.trace(np.asarray(R1).T @ np.asarray(R2)) - 1.0) / 2.0
    return math.degrees(math.acos(max(-1.0, min(1.0, c))))


def Rz(yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])


def tag_corners(size):
    """4 góc trong khung tag, cùng thứ tự và quy ước với tag_core.tag_object_points
    (x sang phải, y lên trên theo hình in, z ra khỏi mặt in)."""
    h = size / 2.0
    return np.array([[-h, h, 0.0], [h, h, 0.0], [h, -h, 0.0], [-h, -h, 0.0]])


def corners_in_cam(t_cam_tag, q_cam_tag, size):
    """4 góc tag trong khung camera, từ tư thế tag (vị trí + quaternion) camera đo được."""
    return apply(R_from_quat(q_cam_tag), t_cam_tag, tag_corners(size))


def corners_in_base_flat(center_base, size, yaw):
    """4 góc tag nằm phẳng, mặt in hướng lên (+z base), trục x tag xoay góc yaw quanh z base."""
    return apply(Rz(yaw), center_base, tag_corners(size))


def solve_pedestal(tags):
    """Cách C. tags: list dict {t_cam, q_cam, size, center_base}.

    Không cần biết tag dán xoay hướng nào (0/90/180/270°): thử mọi tổ hợp, chọn tổ hợp sai số nhỏ nhất.
    Trả về (R, t, sai số từng góc, list yaw độ đã chọn, rms của tổ hợp tốt nhì để so).
    """
    if not tags:
        raise ValueError('Không có tag nào')
    P = np.vstack([corners_in_cam(g['t_cam'], g['q_cam'], g['size']) for g in tags])
    results = []
    for yaws in itertools.product(range(4), repeat=len(tags)):
        Q = np.vstack([corners_in_base_flat(g['center_base'], g['size'], k * math.pi / 2)
                       for g, k in zip(tags, yaws)])
        try:
            R, t = kabsch(P, Q)
        except ValueError:
            continue
        e = residuals(R, t, P, Q)
        results.append((rms(e), R, t, e, [k * 90 for k in yaws]))
    if not results:
        raise ValueError('Không giải được (điểm suy biến)')
    results.sort(key=lambda r: r[0])
    best = results[0]
    second = results[1][0] if len(results) > 1 else float('nan')
    return best[1], best[2], best[3], best[4], second
