"""Logic thuần (không phụ thuộc ROS, không phụ thuộc phần cứng) của driver kẹp ST3215.

Gồm: đổi qua lại giữa góc khớp kẹp (rad, theo URDF) và vị trí servo (ticks, 0..4095 cho 360°),
và bộ theo dõi một lệnh kẹp để biết khi nào xong: tới đích, dừng giữa chừng (đang kẹp vật), hay quá giờ.
"""


def clamp(x, a, b):
    lo, hi = (a, b) if a <= b else (b, a)
    return max(lo, min(hi, x))


class GripperMap:
    """Ánh xạ tuyến tính giữa rad của gripper_gear_right_joint và ticks của servo.

    Hai đầu mút: (rad_open <-> ticks_open) và (rad_close <-> ticks_close).
    Giả định tuyến tính giữa hai đầu mút; đủ cho đóng/mở, cần đo lại nếu cần độ rộng trung gian chính xác.
    """

    def __init__(self, ticks_open=1265, ticks_close=2478, rad_open=1.48353, rad_close=0.087266):
        if ticks_open == ticks_close:
            raise ValueError('ticks_open và ticks_close không được bằng nhau')
        if rad_open == rad_close:
            raise ValueError('rad_open và rad_close không được bằng nhau')
        self.ticks_open = int(ticks_open)
        self.ticks_close = int(ticks_close)
        self.rad_open = float(rad_open)
        self.rad_close = float(rad_close)

    def rad_to_ticks(self, rad):
        """Góc (rad) -> ticks, bị kẹp trong [đóng, mở] để không ra ngoài hành trình đã đo."""
        r = clamp(rad, self.rad_open, self.rad_close)
        k = (r - self.rad_open) / (self.rad_close - self.rad_open)
        return int(round(self.ticks_open + k * (self.ticks_close - self.ticks_open)))

    def ticks_to_rad(self, ticks):
        """Ticks -> góc (rad), bị kẹp trong [đóng, mở] để /joint_states không vượt giới hạn URDF
        (MoveIt từ chối lập kế hoạch khi trạng thái đầu nằm ngoài giới hạn)."""
        k = (ticks - self.ticks_open) / float(self.ticks_close - self.ticks_open)
        return clamp(self.rad_open + k * (self.rad_close - self.rad_open), self.rad_open, self.rad_close)

    def outside_travel(self, ticks):
        """Số ticks mà `ticks` nằm ngoài hành trình [mở, đóng]; 0 nếu nằm trong."""
        lo, hi = sorted((self.ticks_open, self.ticks_close))
        return max(lo - ticks, ticks - hi, 0)

    def toward_close(self, ticks, amount):
        """Dời `ticks` thêm `amount` ticks về phía đóng, không vượt ticks_close."""
        step = amount if self.ticks_close > self.ticks_open else -amount
        return int(clamp(ticks + step, self.ticks_open, self.ticks_close))


class MoveWatcher:
    """Theo dõi một lệnh kẹp, gọi update() mỗi chu kỳ đọc servo.

    Trả về một trong: 'moving', 'reached', 'stalled', 'timeout'.
      reached  vị trí cách đích không quá tol_ticks.
      stalled  chưa tới đích nhưng vị trí không đổi (>= stall_ticks) trong stall_s giây
               (thường là kẹp đã chạm vật). Có thời gian chờ ban đầu grace_s để servo kịp tăng tốc.
      timeout  quá timeout_s giây kể từ lúc bắt đầu.
    """

    def __init__(self, goal_ticks, now, tol_ticks=15, stall_s=0.5, stall_ticks=3, grace_s=0.4, timeout_s=5.0):
        self.goal = int(goal_ticks)
        self.t0 = now
        self.tol = tol_ticks
        self.stall_s = stall_s
        self.stall_ticks = stall_ticks
        self.grace_s = grace_s
        self.timeout_s = timeout_s
        self._ref = None
        self._t_ref = now

    def update(self, ticks, now):
        if abs(ticks - self.goal) <= self.tol:
            return 'reached'
        if self._ref is None or abs(ticks - self._ref) >= self.stall_ticks:
            self._ref = ticks
            self._t_ref = now
        if now - self.t0 >= self.grace_s and now - self._t_ref >= self.stall_s:
            return 'stalled'
        if now - self.t0 > self.timeout_s:
            return 'timeout'
        return 'moving'


def parse_command(text, gmap):
    """Lệnh chữ cho topic /gripper/command: 'open', 'close' hoặc một số (rad).

    Trả về ticks, hoặc None nếu không hiểu lệnh.
    """
    s = str(text).strip().lower()
    if s == 'open':
        return gmap.ticks_open
    if s == 'close':
        return gmap.ticks_close
    try:
        return gmap.rad_to_ticks(float(s))
    except ValueError:
        return None


# bit lỗi trong gói trả lời của servo STS (STservo_sdk/protocol_packet_handler.py)
ERR_BITS = ((1, 'điện áp'), (2, 'cảm biến góc'), (4, 'quá nhiệt'), (8, 'quá dòng'), (32, 'quá tải'))
ERR_PROTECT = 4 | 8 | 32   # các lỗi bảo vệ làm servo ngừng ra lực


def error_text(err):
    """Byte lỗi của servo -> chuỗi dễ đọc ('' nếu không lỗi)."""
    return ', '.join(name for bit, name in ERR_BITS if err & bit)
