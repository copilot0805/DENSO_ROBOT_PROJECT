"""Hình học thuần (không ROS) cho chuỗi gắp: tư thế kẹp, điểm lùi dọc trục tiếp cận, quaternion.

Quy ước (xem rc5_description/urdf/rc5.xacro): khung `tcp` có trục z là hướng tiếp cận vật,
trục x là phương hai ngón khép lại. Gắp từ trên xuống: z_tcp = -Z của base_link,
x_tcp nằm ngang, quay một góc `yaw` quanh Z (yaw = 0 thì x_tcp trùng X của base_link).
Ma trận quay viết dạng list 3x3 theo hàng; cột j là trục j của tcp biểu diễn trong base_link.
"""
import math


def wrap_pi(a):
    """Đưa góc về (-pi, pi]."""
    a = math.fmod(a + math.pi, 2.0 * math.pi)
    if a <= 0.0:
        a += 2.0 * math.pi
    return a - math.pi


def top_down_rotation(yaw):
    """Rz(yaw) * Rx(pi): x = (c, s, 0), y = (s, -c, 0), z = (0, 0, -1)."""
    c, s = math.cos(yaw), math.sin(yaw)
    return [[c, s, 0.0],
            [s, -c, 0.0],
            [0.0, 0.0, -1.0]]


def column(R, j):
    return [R[0][j], R[1][j], R[2][j]]


def quat_from_matrix(R):
    """Ma trận quay -> quaternion (x, y, z, w), w >= 0."""
    m00, m01, m02 = R[0]
    m10, m11, m12 = R[1]
    m20, m21, m22 = R[2]
    tr = m00 + m11 + m22
    if tr > 0.0:
        s = math.sqrt(tr + 1.0) * 2.0
        w, x, y, z = 0.25 * s, (m21 - m12) / s, (m02 - m20) / s, (m10 - m01) / s
    elif m00 > m11 and m00 > m22:
        s = math.sqrt(1.0 + m00 - m11 - m22) * 2.0
        w, x, y, z = (m21 - m12) / s, 0.25 * s, (m01 + m10) / s, (m02 + m20) / s
    elif m11 > m22:
        s = math.sqrt(1.0 + m11 - m00 - m22) * 2.0
        w, x, y, z = (m02 - m20) / s, (m01 + m10) / s, 0.25 * s, (m12 + m21) / s
    else:
        s = math.sqrt(1.0 + m22 - m00 - m11) * 2.0
        w, x, y, z = (m10 - m01) / s, (m02 + m20) / s, (m12 + m21) / s, 0.25 * s
    n = math.sqrt(x * x + y * y + z * z + w * w)
    q = [x / n, y / n, z / n, w / n]
    if q[3] < 0.0:
        q = [-v for v in q]
    return tuple(q)


def matrix_from_quat(q):
    x, y, z, w = q
    return [[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
            [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
            [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]]


def back_off(pos, R, dist):
    """Điểm cách `pos` một đoạn `dist` NGƯỢC hướng tiếp cận (trục z của tcp). Gắp từ trên: điểm phía trên."""
    z = column(R, 2)
    return [pos[i] - dist * z[i] for i in range(3)]


def tilt_from_down(R):
    """Góc (rad) giữa trục tiếp cận z_tcp và hướng thẳng xuống (0, 0, -1)."""
    return math.acos(max(-1.0, min(1.0, -R[2][2])))


def yaw_of(R):
    """Góc quay quanh Z của trục x_tcp (chiếu lên mặt ngang)."""
    return math.atan2(R[1][0], R[0][0])


def yaw_candidates(yaw):
    """Kẹp hai ngón đối xứng: yaw và yaw + pi cho cùng một cách kẹp. Thử cả hai, chọn cái ít xoay cổ tay hơn."""
    return [wrap_pi(yaw), wrap_pi(yaw + math.pi)]


def joint_distance(a, b):
    """Độ lệch lớn nhất giữa hai cấu hình khớp (rad)."""
    return max(abs(x - y) for x, y in zip(a, b))
