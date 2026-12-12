"""Chạy danh sách bước gắp đặt qua một "client" MoveIt (thuần Python; client thật nằm ở moveit_client.py).

Client cần có:
  current_arm() -> list 6 rad | None         current_gripper() -> rad | None
  compute_ik(pos, quat, seed) -> list 6 rad | None
  plan_joints(goal, start) -> (Plan | None, thông báo)
  cartesian(pos, quat, start) -> (Plan | None, fraction, thông báo)
  execute(plan) -> (ok, thông báo)            gripper(value) -> (ok, thông báo)
  set_executor_profile(dict) -> bool          display(list Plan, timeline=[('arm', Plan) | ('grip', rad)])
Plan.points: list các cấu hình 6 khớp (rad) theo thứ tự joint_1..joint_6.

Chế độ dry_run: chỉ lập kế hoạch, bước sau bắt đầu từ điểm cuối của bước trước, cuối cùng hiển thị
toàn bộ trong RViz. Chế độ chạy thật: mỗi bước lập kế hoạch từ trạng thái hiện tại của robot,
hỏi xác nhận (nếu confirm) rồi mới chạy. Gặp lỗi thì dừng ngay, không chạy bước sau.
"""
import math
import time
from collections import namedtuple

from rc5_pick.geometry import joint_distance, quat_from_matrix, top_down_rotation, yaw_candidates

Plan = namedtuple('Plan', 'msg points')


class StepError(RuntimeError):
    pass


class Runner:
    def __init__(self, client, cfg, dry_run=False, confirm=True, ask=input, log=print, sleep=time.sleep,
                 should_stop=None):
        self.c = client
        self.cfg = cfg
        self.dry = dry_run
        self.confirm = confirm and not dry_run
        self.ask = ask
        self.log = log
        self.sleep = sleep
        self.should_stop = should_stop or (lambda: False)   # bảng dạy: nút Dừng
        s = cfg['safety']
        m = float(s['margin_deg'])
        self.lo = [math.radians(v + m) for v in s['lim_lo_deg']]
        self.hi = [math.radians(v - m) for v in s['lim_hi_deg']]
        self.wrist_sing = math.radians(float(s['wrist_singular_deg']))
        self.wrist_warn = math.radians(float(s['wrist_warn_deg']))
        cc = cfg['cartesian']
        self.min_fraction = float(cc['min_fraction'])
        self.max_jump = math.radians(float(cc['max_joint_jump_deg']))
        self.q = None
        self.yaw = {}
        self.plans = []
        self.timeline = []   # dry-run: thứ tự đoạn tay máy và đóng/mở kẹp để phát lại trong RViz

    # ------------------------------------------------------------------ chạy
    def run(self, steps):
        self.q = self.c.current_arm()
        if self.q is None:
            raise StepError('chưa nhận được /joint_states của tay máy')
        n = len(steps)
        for i, st in enumerate(steps, 1):
            label = '[%d/%d] %s' % (i, n, st.title)
            if self.should_stop():
                raise StepError('dừng theo yêu cầu trước %s' % label)
            if st.kind == 'gripper':
                self._gripper(st, label)
                continue
            if st.kind == 'wait':
                if self.dry:
                    self.log('%s: (dry-run, bỏ qua chờ %.1f s)' % (label, st.data))
                else:
                    self.log('%s: chờ %.1f s' % (label, st.data))
                    self.sleep(float(st.data))
                continue
            if st.kind == 'joints':
                plan = self._plan_joints(st.data, label)
            elif st.kind == 'pose':
                plan = self._plan_pose(st, label)
            elif st.kind == 'cartesian':
                plan = self._plan_cartesian(st, label)
            else:
                raise StepError('bước lạ: %s' % st.kind)
            self._check_limits(plan, label)
            self._check_wrist(plan, label, st.kind == 'cartesian')
            if self.dry:
                self.plans.append(plan)
                self.timeline.append(('arm', plan))
                self.q = list(plan.points[-1])
                self.log('%s: lập kế hoạch OK (%d điểm)' % (label, len(plan.points)))
            else:
                if not self._ask(label):
                    continue
                self._execute(plan, label, st.kind == 'cartesian')
        if self.dry and self.plans:
            self.c.display(self.plans, timeline=self.timeline)
            self.log('Đã gửi %d đoạn quỹ đạo lên RViz (Planned Path / Trajectory Slider).' % len(self.plans))

    # ------------------------------------------------------------------ các loại bước
    def _start(self):
        return list(self.q) if self.dry else None

    def _plan_joints(self, goal, label):
        plan, msg = self.c.plan_joints(goal, self._start())
        if plan is None or not plan.points:
            raise StepError('%s: không lập được kế hoạch (%s)' % (label, msg))
        return plan

    def _plan_pose(self, st, label):
        pos = st.data['pos']
        best = None
        for yaw in yaw_candidates(st.data['yaw']):
            quat = quat_from_matrix(top_down_rotation(yaw))
            sol = self.c.compute_ik(pos, quat, list(self.q))
            if sol is None:
                continue
            d = joint_distance(sol, self.q)
            if best is None or d < best[0]:
                best = (d, yaw, sol)
        if best is None:
            raise StepError('%s: không tìm được IK cho điểm (%.3f, %.3f, %.3f) với kẹp hướng xuống: '
                            'ngoài tầm với, gần giới hạn khớp hoặc va chạm' % ((label,) + tuple(pos)))
        _, yaw, sol = best
        self.yaw[st.group] = yaw
        self.log('%s: chọn yaw kẹp %.1f°' % (label, math.degrees(yaw)))
        return self._plan_joints(sol, label)

    def _plan_cartesian(self, st, label):
        if 'quat' in st.data:            # điểm dạy tay (M3): giữ đúng hướng kẹp lúc dạy
            quat = tuple(st.data['quat'])
        else:                            # chuỗi gắp (M7): kẹp chúc xuống, yaw đã chọn ở bước 'pose'
            yaw = self.yaw.get(st.group)
            if yaw is None:
                yaw = st.data['yaw']
            quat = quat_from_matrix(top_down_rotation(yaw))
        plan, fraction, msg = self.c.cartesian(st.data['pos'], quat, self._start())
        if plan is None or not plan.points:
            raise StepError('%s: không tính được đường thẳng (%s)' % (label, msg))
        if fraction < self.min_fraction:
            raise StepError('%s: chỉ đi thẳng được %.0f%% quãng đường (cần %.0f%%): vướng giới hạn khớp, '
                            'điểm kỳ dị hoặc va chạm' % (label, fraction * 100, self.min_fraction * 100))
        for a, b in zip(plan.points, plan.points[1:]):
            if joint_distance(a, b) > self.max_jump:
                raise StepError('%s: có bước nhảy khớp %.1f° giữa hai điểm liên tiếp (cổ tay lật?)'
                                % (label, math.degrees(joint_distance(a, b))))
        return plan

    def _gripper(self, st, label):
        if self.dry:
            self.timeline.append(('grip', float(st.data)))
            self.log('%s: (dry-run: không điều khiển kẹp, chỉ thể hiện khi phát lại trong RViz)' % label)
            return
        if not self._ask(label):
            return
        ok, msg = self.c.gripper(st.data)
        if not ok:
            raise StepError('%s: lỗi kẹp (%s)' % (label, msg))
        g = self.cfg['gripper']
        if abs(st.data - float(g['close'])) < 1e-6:
            cur = self.c.current_gripper()
            if cur is not None and abs(cur - float(g['close'])) < float(g['empty_tol']):
                self.log('%s: CẢNH BÁO kẹp đóng hết, có thể không có vật trong kẹp' % label)
            else:
                self.log('%s: OK, kẹp dừng ở %s rad (đang giữ vật)' % (label, '?' if cur is None else '%.3f' % cur))
        else:
            self.log('%s: OK' % label)

    # ------------------------------------------------------------------ kiểm tra
    def _check_limits(self, plan, label):
        for p in plan.points:
            for j, v in enumerate(p):
                if v < self.lo[j] or v > self.hi[j]:
                    raise StepError('%s: khớp J%d tới %.1f°, ngoài giới hạn cho phép [%.1f, %.1f]° '
                                    '(bộ chạy quỹ đạo sẽ từ chối)'
                                    % (label, j + 1, math.degrees(v), math.degrees(self.lo[j]),
                                       math.degrees(self.hi[j])))

    def _check_wrist(self, plan, label, cartesian):
        pts = plan.points if cartesian else plan.points[-1:]
        j5 = min(abs(p[4]) for p in pts)
        if cartesian and j5 < self.wrist_sing:
            raise StepError('%s: J5 về %.1f° (điểm kỳ dị cổ tay, J4 và J6 có thể quay nhanh): '
                            'dời vật ra xa/gần hơn hoặc đổi độ cao' % (label, math.degrees(j5)))
        if j5 < self.wrist_warn:
            self.log('%s: chú ý J5 = %.1f°, gần điểm kỳ dị cổ tay' % (label, math.degrees(j5)))

    # ------------------------------------------------------------------ chạy thật
    def _ask(self, label):
        if not self.confirm:
            self.log(label)
            return True
        ans = self.ask('%s  [Enter: chạy, s: bỏ qua, q: dừng] ' % label).strip().lower()
        if ans == 'q':
            raise StepError('dừng theo yêu cầu')
        return ans != 's'

    def _execute(self, plan, label, cartesian):
        prof = self.cfg['executor']
        if cartesian:
            self.c.set_executor_profile(prof['cartesian'])
        try:
            ok, msg = self.c.execute(plan)
        finally:
            if cartesian:
                self.c.set_executor_profile(prof['free'])
        if not ok:
            raise StepError('%s: chạy quỹ đạo lỗi (%s)' % (label, msg))
        q = self.c.current_arm()
        self.q = list(q) if q is not None else list(plan.points[-1])
        self.log('%s: xong' % label)
