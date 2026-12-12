"""Logic thuần (không phụ thuộc ROS) cho jog liên tục khi GIỮ nút trên bảng dạy.

Bảng dạy phát liên tục (20 lần/s) một ĐÍCH khớp đang dịch dần; bộ chạy quỹ đạo đuổi theo đích đó:
  - mỗi điểm gửi xuống RC5 nằm trên đoạn từ điểm đã gửi cuối tới đích, và cách vị trí thực của robot
    không quá `lead_deg` ở mọi khớp, nên khi thả nút robot dừng trong khoảng `lead_deg`;
  - tối đa `max_inflight` điểm đang chờ, điểm mới cách điểm trước ít nhất `min_step_deg`
    (đích đã đứng yên `settle_s` thì gửi nốt phần lẻ còn lại).

Khác MoveIt Servo (luận văn): điểm mới luôn tính tiếp từ điểm đã gửi cuối chứ không tính lại từ vị trí thực
của robot, nên không có hiện tượng "giật lùi" khi robot chạy chậm hơn lệnh (luận văn phải thêm Trend Learning
trong hardware interface để chặn chuyện này).

Đơn vị: độ. Thời gian: giây (đồng hồ đơn điệu do bên gọi đưa vào).
"""
from collections import deque

from rc5_control.path_follower import box_exit, lerp, linf, retire_passed


class JogFollower:
    def __init__(self, lead_deg=2.0, max_inflight=3, tol_reach_deg=0.3, min_step_deg=0.5, settle_s=0.15):
        if lead_deg <= 0 or min_step_deg <= 0:
            raise ValueError('lead_deg và min_step_deg phải > 0')
        self.lead = float(lead_deg)
        self.max_inflight = max(1, int(max_inflight))
        self.tol_reach = float(tol_reach_deg)
        self.min_step = float(min_step_deg)
        self.settle = float(settle_s)
        self.target = None          # đích hiện tại (None: đã dừng, không gửi thêm)
        self._sent_target = None    # đích đã được gửi trọn (không gửi lại cùng một đích)
        self.t_target = 0.0         # lúc đích đổi lần cuối
        self.inflight = deque()
        self.front_since = None
        self.n_sent = 0

    # ---- lệnh từ bảng dạy ----
    def set_target(self, target, now):
        t = tuple(float(x) for x in target)
        if self.target is None or linf(t, self.target) > 1e-9:
            self.t_target = now
        self.target = t

    def stop(self):
        """Ngừng gửi điểm mới. Robot đi nốt các điểm đã gửi (cách nó không quá lead_deg)."""
        self.target = None

    # ---- phản hồi từ robot ----
    def on_feedback(self, cur, now):
        if retire_passed(self.inflight, cur, self.tol_reach):
            self.front_since = now

    def stalled(self, now, timeout_s):
        return bool(self.inflight) and self.front_since is not None and (now - self.front_since) > timeout_s

    def idle(self):
        return self.target is None and not self.inflight

    # ---- chọn điểm tiếp theo ----
    def next_target(self, cur, now):
        if self.target is None or len(self.inflight) >= self.max_inflight:
            return None
        if self._sent_target == self.target:
            return None     # đã gửi đúng đích này rồi: không gửi lại (tránh gửi chỉnh vi mô liên tục)
        if not self.inflight and linf(cur, self.target) < 0.02:
            return None     # robot đã ở đích
        base = self.inflight[-1] if self.inflight else tuple(cur)
        # robot tụt lại quá xa so với điểm đã gửi cuối: đợi nó đuổi kịp
        if self.inflight and linf(base, cur) > self.lead + 1e-6:
            return None
        if linf(base, self.target) < 1e-6:
            return None
        s = box_exit(base, self.target, cur, self.lead, 0.0)
        if s <= 1e-9:
            return None
        p = lerp(base, self.target, s)
        step = linf(p, base)
        if step < self.min_step:
            # phần lẻ cuối cùng: chỉ gửi khi đích đã đứng yên (người dùng đã dừng tay) và tới được hết
            settled = (now - self.t_target) >= self.settle
            if not (s >= 1.0 - 1e-9 and settled and step >= 0.02):
                return None
        if not self.inflight:
            self.front_since = now
        if s >= 1.0 - 1e-9:
            p = self.target
            self._sent_target = self.target
        self.inflight.append(p)
        self.n_sent += 1
        return p
