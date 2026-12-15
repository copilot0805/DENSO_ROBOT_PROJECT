"""M6: tư thế vật từ tư thế tag trong base_link, hàm thuần, không phụ thuộc ROS.

Quy ước: tag dán trên mặt trên của vật, trục z của tag ra khỏi mặt in (hướng lên khi vật nằm phẳng).
    tâm vật = vị trí tag − [0, 0, h/2]      (h: chiều cao vật, base_link có z hướng lên)
    tilt    = góc giữa z tag và z base_link = acos(R[2,2])
    yaw     = atan2(R[1,0], R[0,0])           (hướng trục x của tag chiếu lên mặt phẳng xy)
"""
import math
from collections import deque

import numpy as np

from rc5_vision.kabsch import R_from_quat, Rz, quat_from_R


def wrap(a):
    """Đưa góc về (−π, π]."""
    return math.atan2(math.sin(a), math.cos(a))


def tag_to_object(t, q, height):
    """t (3), q (x y z w): tư thế tag trong base_link. Trả về (center np 3, yaw rad, tilt độ)."""
    R = R_from_quat(q)
    center = np.asarray(t, dtype=float).reshape(3) - np.array([0.0, 0.0, height / 2.0])
    tilt = math.degrees(math.acos(max(-1.0, min(1.0, R[2, 2]))))
    yaw = math.atan2(R[1, 0], R[0, 0])
    return center, yaw, tilt


def object_quat(yaw):
    """Quaternion (x y z w) của Rz(yaw): vật nằm phẳng, z hướng lên."""
    return quat_from_R(Rz(yaw))


def circular_median(angles, ref):
    """Trung vị góc: quy từng góc về quanh ref (lệch trong (−π, π]) rồi lấy trung vị, tránh nhảy ở ±π."""
    d = [wrap(a - ref) for a in angles]
    return wrap(ref + float(np.median(d)))


class ObjectFilter:
    """Cửa sổ trượt cho một vật: giữ tối đa `window` số đo, bỏ số đo cũ hơn max_age (s) và stamp trùng."""

    def __init__(self, window=5, max_age=0.5, max_tilt_deg=15.0):
        self.window = int(window)
        self.max_age = float(max_age)
        self.max_tilt_deg = float(max_tilt_deg)
        self.buf = deque(maxlen=self.window)   # (stamp, center, yaw, tilt)

    def add(self, stamp, center, yaw, tilt):
        """Thêm số đo (stamp: giây). Trả về False nếu trùng stamp với số đo đã có."""
        stamp = float(stamp)
        if any(s == stamp for s, *_ in self.buf):
            return False
        self.buf.append((stamp, np.asarray(center, dtype=float).reshape(3), float(yaw), float(tilt)))
        return True

    def prune(self, now):
        self.buf = deque((m for m in self.buf if now - m[0] <= self.max_age), maxlen=self.window)

    def __len__(self):
        return len(self.buf)

    def result(self, now):
        """Trả về (center, yaw, tilt, graspable, age) hoặc None nếu không còn số đo hợp lệ."""
        self.prune(float(now))
        if not self.buf:
            return None
        latest = max(self.buf, key=lambda m: m[0])
        centers = np.array([m[1] for m in self.buf])
        center = np.median(centers, axis=0)
        yaw = circular_median([m[2] for m in self.buf], latest[2])
        tilt = float(np.median([m[3] for m in self.buf]))
        return center, yaw, tilt, tilt <= self.max_tilt_deg, float(now) - latest[0]
