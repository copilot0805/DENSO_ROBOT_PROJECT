"""Robot ảo mô phỏng cách RC5 xử lý hàng đợi điểm (DRIVEA @P ... NEXT), không phụ thuộc ROS.

Dùng cho chế độ `mode:=sim` của bộ chạy quỹ đạo và cho test: robot đi lần lượt tới từng điểm trong
hàng đợi với tốc độ tối đa `speed_deg_s` (các khớp về đích cùng lúc), "đi qua" điểm trung gian khi
còn cách nó dưới `blend_deg`, và dừng hẳn ở điểm cuối của hàng đợi.
"""
from collections import deque

from rc5_control.path_follower import linf


class SimRobot:
    def __init__(self, q0, speed_deg_s=40.0, blend_deg=1.0, tol_deg=0.05):
        self.q = [float(x) for x in q0]
        self.speed = float(speed_deg_s)
        self.blend = float(blend_deg)
        self.tol = float(tol_deg)
        self.queue = deque()

    def push(self, target):
        self.queue.append(tuple(float(x) for x in target))

    def step(self, dt):
        if not self.queue:
            return
        tgt = self.queue[0]
        d = [t - q for t, q in zip(tgt, self.q)]
        m = max(abs(x) for x in d)
        move = self.speed * dt
        if m <= move:
            self.q = list(tgt)
        else:
            k = move / m
            self.q = [q + x * k for q, x in zip(self.q, d)]
        dist = linf(self.q, tgt)
        if len(self.queue) > 1 and dist < self.blend:
            self.queue.popleft()
        elif dist < self.tol:
            self.queue.popleft()
