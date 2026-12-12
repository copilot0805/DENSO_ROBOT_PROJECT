"""Logic của bảng dạy (không phụ thuộc Qt): chế độ Ảo/Thật, jog giữ nút / nhấn một bước, ghi và sửa bước,
phát lại.

Chế độ Ảo: chỉ "robot bóng" (vẽ trong RViz bằng DisplayRobotState) di chuyển; robot thật đứng yên.
Chế độ Thật: robot thật chạy theo, robot bóng hiện đích đang tới rồi trùng lại với robot thật.

Jog (giống bảng MoveIt-Servo trong luận văn, nhưng không dùng MoveIt Servo):
  - GIỮ nút: jog_begin -> jog_tick (gọi ~20 lần/s) -> jog_end. Đích dịch dần theo tốc độ đặt.
    Ảo: đích là robot bóng. Thật: đích được phát lên  /rc5_trajectory_executor/jog  (send_jog), bộ chạy
    quỹ đạo đuổi theo; đích không được vượt robot thật quá max_ahead_deg nên thả nút là robot dừng ngay.
  - NHẤN NHANH: step() dời đúng một bước (độ hoặc mm).
  Mỗi đích mới được kiểm va chạm (/check_state_validity) và giới hạn khớp trước khi dùng.

client: rc5_pick.moveit_client.MoveItClient (hoặc bản giả trong test), cần current_arm, current_gripper,
compute_fk, compute_ik, plan_joints, execute, gripper, cartesian, set_executor_profile, display;
check_state là tuỳ chọn.
"""
import math
import os
import threading
import time

from rc5_pick.geometry import matrix_from_quat, quat_from_matrix, top_down_rotation, yaw_of
from rc5_pick.runner import Runner, StepError
from rc5_teach import program as P

# tốc độ ứng với 100 %
MAX_JOINT_DEG_S = 30.0
MAX_CART_M_S = 0.10
MAX_ROT_DEG_S = 30.0
GRACE_S = 0.4          # chờ trạng thái jog của bộ chạy quỹ đạo cập nhật trước khi tin vào báo lỗi
NO_REPLY_S = 1.5       # giữ nút lâu thế này mà bộ chạy quỹ đạo chưa từng báo 'active': coi như không có nó
NO_REPLY = ('bộ chạy quỹ đạo không nhận lệnh jog: real.launch.py đang chạy chưa? rc5_control đã build bản mới '
            '(có topic /rc5_trajectory_executor/jog) chưa?')


def _rz(a):
    c, s = math.cos(a), math.sin(a)
    return [[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]]


def _matmul(A, B):
    return [[sum(A[i][k] * B[k][j] for k in range(3)) for j in range(3)] for i in range(3)]


def _linf(a, b):
    return max(abs(x - y) for x, y in zip(a, b))


def tilt_deg(quat):
    """Góc giữa trục tiếp cận (z của tcp) và hướng thẳng xuống, độ. 0 = kẹp chúc thẳng xuống."""
    R = matrix_from_quat(quat)
    return math.degrees(math.acos(max(-1.0, min(1.0, -R[2][2]))))


class TeachError(RuntimeError):
    pass


class _VirtualStart:
    """Bọc client để phát lại dry-run bắt đầu từ tư thế robot bóng thay vì robot thật."""

    def __init__(self, client, q, g):
        self._c, self._q, self._g = client, list(q), g

    def current_arm(self):
        return list(self._q)

    def current_gripper(self):
        return self._g

    def __getattr__(self, name):
        return getattr(self._c, name)


class TeachController:
    def __init__(self, client, cfg, path, log=print, publish_virtual=None, send_jog=None, jog_state=None,
                 clock=time.monotonic, sleep=time.sleep):
        self.c = client
        self.cfg = cfg
        self.path = path
        self.log = log
        self.publish_virtual = publish_virtual or (lambda q, g: None)
        self.send_jog = send_jog or (lambda q: None)        # q: 6 khớp (rad) hoặc None = dừng
        self.jog_state = jog_state or (lambda: 'idle')
        self.clock = clock
        self.sleep = sleep
        self.prog = P.load(path) if os.path.exists(path) else P.new_program(
            os.path.splitext(os.path.basename(path))[0], cfg['frame'])
        self.mode = 'virtual'
        s = cfg['safety']
        m = float(s['margin_deg'])
        self.lo = [math.radians(v + m) for v in s['lim_lo_deg']]
        self.hi = [math.radians(v - m) for v in s['lim_hi_deg']]
        g = cfg['gripper']
        self.g_open, self.g_close = float(g['open']), float(g['close'])
        self.qv = [math.radians(v) for v in cfg['ready_joints_deg']]
        self.gv = self.g_open
        self.cursor = None                # bước đang chọn (0..n-1); bước mới chèn ngay sau nó
        self.ghost_ok, self.ghost_msg = True, ''
        self.max_ahead = math.radians(3.0)
        self.reach_tol = math.radians(0.3)
        self.set_speed(30)
        self._jog = None
        self.stop_flag = threading.Event()

    # ------------------------------------------------------------------ trạng thái
    def set_mode(self, mode):
        if mode not in ('virtual', 'real'):
            raise ValueError(mode)
        self.mode = mode
        self.log('Chế độ: %s' % ('ẢO (chỉ robot bóng di chuyển)' if mode == 'virtual'
                                  else 'THẬT (robot thật chạy theo, robot bóng hiện đích)'))

    def set_speed(self, pct):
        k = max(1.0, min(100.0, float(pct))) / 100.0
        self.speed_pct = k * 100.0
        self.v_joint = math.radians(MAX_JOINT_DEG_S * k)
        self.v_cart = MAX_CART_M_S * k
        self.v_rot = math.radians(MAX_ROT_DEG_S * k)

    def speed_text(self):
        return 'khớp %.0f°/s · XYZ %.0f mm/s · xoay %.0f°/s' % (
            math.degrees(self.v_joint), self.v_cart * 1000.0, math.degrees(self.v_rot))

    def copy_real_to_virtual(self, quiet=False):
        q = self.c.current_arm()
        if q is None:
            raise TeachError('chưa có /joint_states của robot thật')
        self.qv = list(q)
        g = self.c.current_gripper()
        if g is not None:
            self.gv = g
        self.publish_virtual(self.qv, self.gv)
        if not quiet:
            self.log('Robot bóng <- tư thế robot thật')

    def sync_ghost_to_real(self):
        """Chế độ Thật, lúc không jog: robot bóng trùng robot thật. Trả về True nếu có thay đổi."""
        if self.mode != 'real' or self._jog is not None:
            return False
        q, g = self.c.current_arm(), self.c.current_gripper()
        if q is None:
            return False
        g = self.gv if g is None else g
        if _linf(q, self.qv) < 1e-4 and abs(g - self.gv) < 1e-4:
            return False
        self.qv, self.gv = list(q), g
        self.publish_virtual(self.qv, self.gv)
        return True

    def base_q(self):
        if self.mode == 'virtual':
            return list(self.qv)
        q = self.c.current_arm()
        if q is None:
            raise TeachError('chưa có /joint_states của robot thật')
        return q

    def tcp_pose(self, q=None):
        fk = self.c.compute_fk(self.base_q() if q is None else q)
        if fk is None:
            raise TeachError('không tính được vị trí tcp (/compute_fk)')
        return fk

    def _valid(self, q, g=None):
        f = getattr(self.c, 'check_state', None)
        if f is None:
            return None, ''
        return f(q, g)

    def check_ghost(self):
        """Kiểm va chạm của robot bóng (gọi định kỳ từ bảng). Trả về True nếu kết quả thay đổi."""
        ok, msg = self._valid(self.qv, self.gv)
        ok = ok is not False
        changed = ok != self.ghost_ok
        self.ghost_ok, self.ghost_msg = ok, ('' if ok else msg)
        if changed:
            self.publish_virtual(self.qv, self.gv)   # đổi màu robot bóng
        return changed

    # ------------------------------------------------------------------ kiểm tra
    def _limit_error(self, q):
        for j, v in enumerate(q):
            if v < self.lo[j] - 1e-9 or v > self.hi[j] + 1e-9:
                return 'J%d = %.1f° vượt giới hạn cho phép [%.1f, %.1f]°' % (
                    j + 1, math.degrees(v), math.degrees(self.lo[j]), math.degrees(self.hi[j]))
        return None

    def _check_limits(self, q):
        err = self._limit_error(q)
        if err:
            raise TeachError(err)

    def _check_target(self, q):
        self._check_limits(q)
        ok, why = self._valid(q, self.gv)
        if ok is False:
            raise TeachError('dừng: %s' % why)

    def _set_ghost(self, q):
        self.qv = list(q)
        self.ghost_ok, self.ghost_msg = True, ''
        self.publish_virtual(self.qv, self.gv)

    # ------------------------------------------------------------------ di chuyển kiểu MoveIt (xa)
    def _go(self, q):
        """Tới cấu hình q: Ảo đặt robot bóng; Thật lập kế hoạch MoveIt rồi chạy (dùng cho bước xa)."""
        self._check_limits(q)
        if self.mode == 'virtual':
            self._set_ghost(q)
            return
        plan, msg = self.c.plan_joints(q, None)
        if plan is None:
            raise TeachError('không lập được kế hoạch: %s' % msg)
        ok, msg = self.c.execute(plan)
        if not ok:
            raise TeachError('robot thật không chạy được: %s' % msg)

    def point_down(self):
        """Giữ vị trí tcp, đặt kẹp chúc thẳng xuống (giữ góc xoay quanh Z)."""
        q = self.base_q()
        pos, quat = self.tcp_pose(q)
        sol = self.c.compute_ik(pos, quat_from_matrix(top_down_rotation(yaw_of(matrix_from_quat(quat)))), q)
        if sol is None:
            raise TeachError('không có IK để chúc kẹp xuống tại vị trí này')
        self._go(sol)

    def move_real_to_virtual(self):
        plan, msg = self.c.plan_joints(self.qv, None)
        if plan is None:
            raise TeachError('không lập được kế hoạch tới tư thế robot bóng: %s' % msg)
        ok, msg = self.c.execute(plan)
        if not ok:
            raise TeachError('robot thật không chạy được: %s' % msg)
        self.log('Robot thật đã tới tư thế robot bóng')

    def gripper(self, word):
        rad = self.g_open if word == 'open' else self.g_close if word == 'close' else float(word)
        if self.mode == 'virtual':
            self.gv = rad
            self.publish_virtual(self.qv, self.gv)
            return
        ok, msg = self.c.gripper(rad)
        if not ok:
            raise TeachError('kẹp lỗi: %s' % msg)

    # ------------------------------------------------------------------ jog: tính đích
    def _cart_target(self, q, pos, R, axis, amount):
        """Dời tư thế (pos, R) theo trục axis (0..2: m, 3: xoay rad quanh Z) rồi IK. Trả về (q, pos, R)."""
        pos2, R2 = list(pos), R
        if axis < 3:
            pos2[axis] += amount
        else:
            R2 = _matmul(_rz(amount), R)
        fast = self._jog is not None     # đang giữ nút: IK nhanh, va chạm kiểm riêng bằng check_state
        sol = self.c.compute_ik(pos2, quat_from_matrix(R2), q, timeout=0.1 if fast else 0.5,
                                avoid_collisions=not fast)
        if sol is None:
            raise TeachError('không có IK cho (%.3f, %.3f, %.3f): ngoài tầm với hoặc va chạm' % tuple(pos2))
        if _linf(sol, q) > math.radians(8.0) + abs(amount if axis == 3 else 0.0):
            raise TeachError('IK đổi nghiệm đột ngột (gần điểm kỳ dị cổ tay J5≈0?): dùng jog khớp')
        return sol, pos2, R2

    # ------------------------------------------------------------------ jog: giữ nút
    @property
    def jogging(self):
        return self._jog is not None

    def jog_begin(self, kind, axis, sign):
        """kind 'joint' (axis 0..5) hoặc 'cart' (axis 0,1,2 = X,Y,Z của base_link; 3 = xoay quanh Z)."""
        q0 = self.base_q()
        j = {'kind': kind, 'axis': int(axis), 'sign': 1.0 if sign > 0 else -1.0, 'q': list(q0),
             't0': self.clock(), 'active': False, 'q_real0': list(q0)}
        if kind == 'cart':
            pos, quat = self.tcp_pose(q0)
            j['pos'], j['R'] = list(pos), matrix_from_quat(quat)
            if abs(q0[4]) < math.radians(5.0):
                self.log('Cảnh báo: J5 gần 0° (điểm kỳ dị cổ tay), jog thẳng có thể bị chặn')
        elif kind != 'joint':
            raise ValueError(kind)
        self._jog = j

    def _real_state_error(self, t0):
        if self.clock() - t0 < GRACE_S:
            return None
        st = self.jog_state() or ''
        return st[4:].lstrip(': ').strip() or st if st.startswith('lỗi') else None

    def jog_tick(self, dt):
        """Một nhịp khi đang giữ nút. Ném TeachError khi phải dừng (giới hạn, va chạm, IK, lỗi robot)."""
        j = self._jog
        if j is None:
            return
        dt = max(0.0, min(float(dt), 0.2))
        if self.mode == 'real':
            err = self._real_state_error(j['t0'])
            if err:
                raise TeachError(err)
            cur = self.c.current_arm()
            if cur is None:
                raise TeachError('mất /joint_states của robot thật')
            j['active'] = j['active'] or self.jog_state() == 'active' or _linf(cur, j['q_real0']) > 1e-3
            if not j['active'] and self.clock() - j['t0'] > NO_REPLY_S:
                raise TeachError(NO_REPLY)
            if _linf(j['q'], cur) > self.max_ahead:
                self.send_jog(j['q'])       # robot chưa theo kịp: giữ đích, vẫn phát để không bị coi là thả nút
                return
        if j['kind'] == 'joint':
            q = list(j['q'])
            a = j['axis']
            v = q[a] + j['sign'] * self.v_joint * dt
            v = min(max(v, self.lo[a]), self.hi[a])
            if abs(v - q[a]) < 1e-9 and dt > 0:
                raise TeachError('J%d tới giới hạn %.0f°' % (a + 1, math.degrees(v)))
            q[a] = v
        else:
            a = j['axis']
            amount = j['sign'] * (self.v_rot if a == 3 else self.v_cart) * dt
            q, pos, R = self._cart_target(j['q'], j['pos'], j['R'], a, amount)
            err = self._limit_error(q)
            if err:
                raise TeachError('dừng: ' + err)
            j['pos'], j['R'] = pos, R
        ok, why = self._valid(q, self.gv)
        if ok is False:
            raise TeachError('dừng: %s' % why)
        j['q'] = q
        self.qv = list(q)
        self.ghost_ok, self.ghost_msg = True, ''
        self.publish_virtual(self.qv, self.gv)
        if self.mode == 'real':
            self.send_jog(q)

    def jog_end(self):
        j, self._jog = self._jog, None
        if j is not None and self.mode == 'real':
            self.send_jog(None)

    # ------------------------------------------------------------------ jog: nhấn một bước
    def step(self, kind, axis, sign, size):
        """Dời đúng một bước: khớp/xoay `size` độ, X/Y/Z `size` mm."""
        q0 = self.base_q()
        sgn = 1.0 if sign > 0 else -1.0
        if kind == 'joint':
            q = list(q0)
            q[axis] += sgn * math.radians(size)
        else:
            pos, quat = self.tcp_pose(q0)
            amount = sgn * (math.radians(size) if axis == 3 else size / 1000.0)
            q, _, _ = self._cart_target(q0, pos, matrix_from_quat(quat), axis, amount)
        self._check_target(q)
        if self.mode == 'virtual':
            self._set_ghost(q)
        else:
            self._real_go(q)

    def _real_go(self, q, timeout=4.0):
        """Phát đích q lên bộ chạy quỹ đạo cho tới khi robot thật tới nơi (bước nhỏ, không qua MoveIt)."""
        self._set_ghost(q)
        t0 = self.clock()
        active = False
        try:
            while True:
                self.send_jog(q)
                cur = self.c.current_arm()
                if cur is not None and _linf(cur, q) < self.reach_tol:
                    return
                active = active or self.jog_state() == 'active'
                if not active and self.clock() - t0 > NO_REPLY_S:
                    raise TeachError(NO_REPLY)
                err = self._real_state_error(t0)
                if err:
                    raise TeachError(err)
                if self.stop_flag.is_set():
                    raise TeachError('đã dừng')
                if self.clock() - t0 > timeout:
                    raise TeachError('robot thật không tới đích trong %.0f s' % timeout)
                self.sleep(0.05)
        finally:
            self.send_jog(None)

    # API cũ (CLI/test): một bước theo khớp hoặc theo trục
    def jog_joint(self, j, delta_deg):
        self.step('joint', j, 1 if delta_deg > 0 else -1, abs(delta_deg))

    def jog_cart(self, dx=0.0, dy=0.0, dz=0.0, dyaw_deg=0.0):
        for axis, v, scale in ((0, dx, 1000.0), (1, dy, 1000.0), (2, dz, 1000.0), (3, dyaw_deg, 1.0)):
            if v:
                self.step('cart', axis, 1 if v > 0 else -1, abs(v) * scale)

    def set_ghost_joint(self, j, rad):
        """Kéo thanh trượt (chỉ chế độ Ảo): đặt thẳng một khớp của robot bóng."""
        if self.mode != 'virtual':
            raise TeachError('chỉ kéo thanh trượt được ở chế độ Ảo')
        q = list(self.qv)
        q[j] = min(max(float(rad), self.lo[j]), self.hi[j])
        self.qv = q
        self.publish_virtual(self.qv, self.gv)

    # ------------------------------------------------------------------ ghi và sửa chương trình
    def _insert(self, step):
        at = None if self.cursor is None else self.cursor + 1
        self.cursor = P.insert(self.prog, step, at)
        P.save(self.prog, self.path)
        self.log('+ bước %d: %s' % (self.cursor + 1, P.describe(step)))

    def _pose_for_record(self):
        q = self.base_q()
        ok, why = self._valid(q, self.gv if self.mode == 'virtual' else self.c.current_gripper())
        if ok is False:
            raise TeachError('tư thế đang %s: không ghi' % why)
        return q

    def record_free(self):
        self._insert(P.make_joints(self._pose_for_record()))

    def record_line(self):
        q = self._pose_for_record()
        pos, quat = self.tcp_pose(q)
        self._insert(P.make_line(pos, quat, q))

    def record_gripper(self, word):
        self._insert(P.make_gripper(word))

    def record_wait(self, sec):
        self._insert(P.make_wait(sec))

    def _index(self, i):
        n = len(self.prog['steps'])
        if n == 0:
            raise TeachError('chương trình đang trống')
        i = n - 1 if i is None else i
        if not 0 <= i < n:
            raise TeachError('không có bước %d' % (i + 1))
        return i

    def select(self, i):
        self.cursor = None if i is None or i < 0 else min(i, len(self.prog['steps']) - 1)

    def delete_step(self, i=None):
        i = self._index(self.cursor if i is None else i)
        s = P.remove(self.prog, i)
        P.save(self.prog, self.path)
        n = len(self.prog['steps'])
        self.cursor = None if n == 0 else (i - 1 if i > 0 else 0)
        self.log('- đã xoá bước %d: %s' % (i + 1, P.describe(s)))

    def undo(self):
        self.delete_step(len(self.prog['steps']) - 1 if self.prog['steps'] else None)

    def move_step(self, i=None, delta=1):
        i = self._index(self.cursor if i is None else i)
        self.cursor = P.move(self.prog, i, delta)
        P.save(self.prog, self.path)

    def overwrite_step(self, i=None):
        i = self._index(self.cursor if i is None else i)
        s = self.prog['steps'][i]
        if s['type'] == 'joints':
            new = P.make_joints(self._pose_for_record())
        elif s['type'] == 'line':
            q = self._pose_for_record()
            pos, quat = self.tcp_pose(q)
            new = P.make_line(pos, quat, q)
        else:
            raise TeachError('chỉ ghi đè được bước điểm (tự do / thẳng)')
        self.prog['steps'][i] = new
        P.save(self.prog, self.path)
        self.cursor = i
        self.log('* bước %d: %s' % (i + 1, P.describe(new)))

    def goto_step(self, i=None):
        """Đưa robot (bóng hoặc thật, theo chế độ) tới tư thế của một bước để xem/sửa."""
        i = self._index(self.cursor if i is None else i)
        s = self.prog['steps'][i]
        self.cursor = i
        t = s['type']
        if t == 'joints':
            self._go([math.radians(v) for v in s['deg']])
        elif t == 'line':
            seed = [math.radians(v) for v in s['deg']]
            sol = self.c.compute_ik(s['pos'], s['quat'], seed)
            if sol is None:
                raise TeachError('không có IK cho bước %d' % (i + 1))
            self._go(sol)
        elif t == 'gripper':
            self.gripper(s['value'])
        self.log('Đang ở bước %d: %s' % (i + 1, P.describe(s)))

    def steps_text(self):
        return ['%2d. %s' % (i, P.describe(s)) for i, s in enumerate(self.prog['steps'], 1)]

    def open_program(self, path):
        self.path = path
        self.prog = P.load(path) if os.path.exists(path) else P.new_program(
            os.path.splitext(os.path.basename(path))[0], self.cfg['frame'])
        self.cursor = None
        self.log('Chương trình: %s (%d bước)' % (path, len(self.prog['steps'])))

    # ------------------------------------------------------------------ phát lại
    def replay(self, real, loops=1):
        """real=False: dry-run từ tư thế robot bóng (xem ở Trajectory Slider). real=True: chạy robot thật."""
        if not self.prog['steps']:
            raise TeachError('chương trình đang trống')
        steps = P.to_steps(self.prog, self.cfg)
        self.stop_flag.clear()
        client = self.c if real else _VirtualStart(self.c, self.qv, self.gv)
        runner = Runner(client, self.cfg, dry_run=not real, confirm=False, log=self.log,
                        should_stop=self.stop_flag.is_set)
        try:
            for k in range(max(1, loops)):
                if loops > 1:
                    self.log('=== Lần %d/%d ===' % (k + 1, loops))
                runner.run(steps)
        except StepError as e:
            raise TeachError(str(e))
        self.log('Phát lại xong' if real else 'Xem trước xong: bấm Play ở Trajectory Slider trong RViz')
