"""Logic thuần (không phụ thuộc ROS) cho bộ chạy quỹ đạo RC5.

RC5 không nhận thời gian cho từng điểm: TASK32 chạy `DRIVEA @P` tới từng điểm trong hàng đợi
với SPEED cố định. Vì vậy bộ chạy quỹ đạo không bám theo thời gian của MoveIt mà bám theo HÌNH DẠNG
đường đi (đường gấp khúc trong không gian khớp). Mỗi lần gửi, nó chọn điểm xa nhất trên đường mà vẫn
cách vị trí thực của robot không quá `lead_deg` ở mọi khớp, y như cơ chế gating của keyboard_jog:
  - tối đa `max_inflight` điểm đang chờ,
  - điểm mới chỉ gửi khi đã tiến thêm ít nhất `min_step_deg`.

Đơn vị: độ. Mỗi điểm là bộ 6 số (j1..j6).
"""
import math
from collections import deque

ARM_JOINTS = ['joint_1', 'joint_2', 'joint_3', 'joint_4', 'joint_5', 'joint_6']


def linf(a, b):
    """Sai lệch lớn nhất theo từng khớp (giống max_abs_diff trong protocol.hpp)."""
    return max(abs(x - y) for x, y in zip(a, b))


def lerp(a, b, t):
    return tuple(x + t * (y - x) for x, y in zip(a, b))


def build_frame(deg, eol='\r\n'):
    """Gói gửi xuống RC5: "j1,...,j6#LEN" + eol, j = deg*100 làm tròn nhưng không vượt ra xa 0.

    Bản Python của rc5::build_frame trong rc5_driver/src/protocol.hpp (phải cho kết quả giống hệt).
    """
    if len(deg) != 6:
        raise ValueError('cần đúng 6 khớp')
    parts = []
    for d in deg:
        x = d * 100.0
        # std::lround: làm tròn nửa ra xa 0
        v = int(math.floor(abs(x) + 0.5))
        if x < 0:
            v = -v
        # không làm tròn ra xa 0 (168.999 -> 169.00 có thể vượt software limit)
        if abs(float(v)) > abs(x) + 1e-6:
            v += -1 if v > 0 else 1
        parts.append(str(v))
    body = ','.join(parts)
    return '%s#%d%s' % (body, len(body), eol)


def order_trajectory(joint_names, positions, names=ARM_JOINTS, to_deg=True):
    """Đổi các điểm của JointTrajectory sang thứ tự `names` (và sang độ).

    positions: danh sách các điểm, mỗi điểm là dãy vị trí theo thứ tự joint_names (rad).
    Ném ValueError nếu thiếu khớp, sai số phần tử hoặc có giá trị không hữu hạn.
    """
    missing = [n for n in names if n not in joint_names]
    if missing:
        raise ValueError('quỹ đạo thiếu khớp: %s' % ', '.join(missing))
    idx = [list(joint_names).index(n) for n in names]
    out = []
    for k, p in enumerate(positions):
        if len(p) != len(joint_names):
            raise ValueError('điểm %d có %d vị trí, cần %d' % (k, len(p), len(joint_names)))
        row = []
        for i in idx:
            v = float(p[i])
            if not math.isfinite(v):
                raise ValueError('điểm %d có giá trị không hữu hạn' % k)
            row.append(math.degrees(v) if to_deg else v)
        out.append(tuple(row))
    return out


def retire_passed(pts, cur, tol_reach):
    """Bỏ khỏi đầu hàng đợi `pts` (deque) các điểm robot đã tới/đi qua; trả về số điểm đã bỏ.

    Một điểm k coi là đã qua khi robot cách nó dưới tol_reach, hoặc robot đã gần điểm k+1 hơn chính điểm k
    (cùng quy tắc với keyboard_jog). Xét từ điểm chờ MUỘN NHẤT trở về: điểm k đã qua thì mọi điểm trước k
    cũng đã qua. Nhờ vậy khi robot cắt góc (DRIVEA @P đi lướt) và bỏ qua vài điểm trung gian rồi dừng ở điểm
    cuối hàng đợi, sổ sách không bị kẹt.
    """
    n = len(pts)
    k_done = -1
    for k in range(n - 1, -1, -1):
        p = pts[k]
        if linf(cur, p) < tol_reach or (k < n - 1 and linf(cur, pts[k + 1]) < linf(p, pts[k + 1])):
            k_done = k
            break
    for _ in range(k_done + 1):
        pts.popleft()
    return k_done + 1


def box_exit(a, b, cur, lead, t0=0.0):
    """s lớn nhất trong [t0, 1] để lerp(a, b, s) còn trong hình hộp |x - cur| <= lead ở mọi khớp."""
    s_max = 1.0
    for ai, bi, ci in zip(a, b, cur):
        d = bi - ai
        if abs(d) < 1e-12:
            continue
        c = ai - ci
        s1 = (-lead - c) / d
        s2 = (lead - c) / d
        s_max = min(s_max, max(s1, s2))
    return max(t0, s_max)


def check_limits(path, lo, hi, margin):
    """Kiểm tra mọi điểm nằm trong [lo+margin, hi-margin]. Trả về None nếu ổn, ngược lại là câu báo lỗi."""
    for k, p in enumerate(path):
        for i, v in enumerate(p):
            a, b = lo[i] + margin, hi[i] - margin
            if v < a - 1e-9 or v > b + 1e-9:
                return 'điểm %d: joint_%d = %.2f° ngoài giới hạn an toàn [%.1f, %.1f]' % (k, i + 1, v, a, b)
    return None


class PathFollower:
    """Bám đường gấp khúc `path` theo vị trí thực của robot (xem mô tả ở đầu file)."""

    def __init__(self, path, lead_deg=3.5, max_inflight=3, tol_reach_deg=0.3,
                 min_step_deg=1.0, dedupe_deg=0.02):
        if not path:
            raise ValueError('quỹ đạo rỗng')
        pts = [tuple(float(x) for x in p) for p in path]
        cleaned = [pts[0]]
        for p in pts[1:]:
            if linf(p, cleaned[-1]) >= dedupe_deg:
                cleaned.append(p)
        # điểm cuối phải đúng là điểm cuối của quỹ đạo gốc
        if len(cleaned) > 1 and linf(cleaned[-1], pts[-1]) > 0:
            cleaned[-1] = pts[-1]
        self.q = cleaned
        self.lead = float(lead_deg)
        self.max_inflight = int(max_inflight)
        self.tol_reach = float(tol_reach_deg)
        self.min_step = float(min_step_deg)

        self.seg = 0            # đoạn đang xét: q[seg] -> q[seg+1]
        self.t = 0.0            # tham số trên đoạn
        self.started = False
        self.sent_final = len(self.q) == 1
        self.inflight = deque()  # các điểm đã gửi, chưa được robot đi qua
        self.front_since = None
        self.n_sent = 0

    # ---- thông tin ----
    @property
    def goal(self):
        return self.q[-1]

    def point_at_progress(self):
        if self.seg >= len(self.q) - 1:
            return self.q[-1]
        return lerp(self.q[self.seg], self.q[self.seg + 1], self.t)

    def progress(self):
        """Tỉ lệ đã gửi (0..1) theo số đoạn, chỉ để báo tiến độ."""
        n = len(self.q) - 1
        if n <= 0 or self.sent_final:
            return 1.0
        return min(1.0, (self.seg + self.t) / n)

    # ---- phản hồi từ robot ----
    def on_feedback(self, cur, now):
        """Bỏ các điểm robot đã tới/đi qua.

        Một điểm k coi là đã qua khi robot cách nó dưới tol_reach, hoặc robot đã gần điểm k+1 hơn
        chính điểm k (cùng quy tắc với keyboard_jog). Xét từ điểm chờ MUỘN NHẤT trở về: điểm k đã qua thì
        mọi điểm trước k cũng đã qua. Nhờ vậy khi robot cắt góc (DRIVEA @P đi lướt) và bỏ qua vài điểm
        trung gian rồi dừng ở điểm cuối hàng đợi, sổ sách không bị kẹt (lỗi cũ: còn 3 điểm "đang chờ"
        trong khi robot đã dừng, báo "robot không tới điểm trong 3 s").
        """
        if retire_passed(self.inflight, cur, self.tol_reach):
            self.front_since = now

    def stalled(self, now, timeout_s):
        return bool(self.inflight) and self.front_since is not None and (now - self.front_since) > timeout_s

    def done(self):
        return self.sent_final and not self.inflight

    # ---- chọn điểm tiếp theo ----
    def _exit_param(self, a, b, cur, t0):
        """s lớn nhất trong [t0, 1] để lerp(a,b,s) còn trong hình hộp |x - cur| <= lead ở mọi khớp."""
        return box_exit(a, b, cur, self.lead, t0)

    def next_target(self, cur, now):
        """Trả về điểm cần gửi (tuple 6 số) hoặc None nếu chưa nên gửi."""
        if self.sent_final or len(self.inflight) >= self.max_inflight:
            return None
        p0 = self.point_at_progress()
        # robot tụt lại quá xa so với điểm đã gửi cuối: đợi nó đuổi kịp
        if self.started and linf(p0, cur) > self.lead + 1e-6:
            return None

        seg, t = self.seg, self.t
        target, final = None, False
        n_seg = len(self.q) - 1
        while True:
            if seg >= n_seg:
                target, final = self.q[-1], True
                break
            a, b = self.q[seg], self.q[seg + 1]
            s = self._exit_param(a, b, cur, t)
            if s >= 1.0 - 1e-12:
                seg, t = seg + 1, 0.0   # cuối đoạn còn nằm trong hình hộp: sang đoạn kế
                continue
            target, final = lerp(a, b, s), False
            t = s
            break

        # bước tối thiểu (trừ điểm cuối) để tránh hàng đợi toàn điểm sát nhau
        last = self.inflight[-1] if self.inflight else p0
        if not final and linf(target, last) < self.min_step:
            return None

        self.seg, self.t = seg, t
        self.started = True
        if final:
            self.sent_final = True
            self.seg = n_seg
            self.t = 0.0
        if not self.inflight:
            self.front_since = now
        self.inflight.append(target)
        self.n_sent += 1
        return target
