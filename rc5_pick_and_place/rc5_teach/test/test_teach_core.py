import math
import os
import sys

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', '..', 'rc5_pick'))

from rc5_pick.geometry import matrix_from_quat, quat_from_matrix, top_down_rotation, yaw_of  # noqa: E402
from rc5_pick.runner import Plan  # noqa: E402
from rc5_pick.sequence import DEFAULTS, merge  # noqa: E402
from rc5_teach import program as P  # noqa: E402
from rc5_teach.teach_core import TeachController, TeachError  # noqa: E402

CFG = merge(DEFAULTS, {})


class Fake:
    """FK giả: pos = (q1, q2, q3), kẹp chúc xuống với yaw = q6 (+ nghiêng theo q4). IK là nghịch đảo."""

    def __init__(self):
        self.q = [0.0, 0.3, 0.2, 0.0, 0.8, 0.2]
        self.g = 1.4
        self.log = []
        self.collide = None          # hàm q -> True nếu va chạm (None: không có dịch vụ kiểm)
        self.jog = []                # các lệnh send_jog
        self.robot_speed = 0.5       # rad/s của robot thật giả khi đuổi theo đích jog
        self.t = 0.0

    # robot thật giả: đuổi theo đích jog cuối cùng mỗi khi thời gian trôi
    def send_jog(self, q):
        self.jog.append(None if q is None else list(q))

    def clock(self):
        return self.t

    def sleep(self, dt):
        self.t += dt
        tgt = next((x for x in reversed(self.jog) if x is not None), None)
        if tgt is not None:
            d = max(abs(a - b) for a, b in zip(tgt, self.q))
            k = 1.0 if d <= self.robot_speed * dt else self.robot_speed * dt / d
            self.q = [b + (a - b) * k for a, b in zip(tgt, self.q)]

    def current_arm(self): return list(self.q)
    def current_gripper(self): return self.g

    def compute_fk(self, q):
        R = top_down_rotation(q[5])
        return [q[0], q[1], q[2]], list(quat_from_matrix(R))

    def compute_ik(self, pos, quat, seed, **kw):
        if pos[2] < 0:
            return None
        return [pos[0], pos[1], pos[2], 0.0, 0.8, yaw_of(matrix_from_quat(quat))]

    def plan_joints(self, goal, start):
        s = start if start is not None else self.q
        self.log.append(('plan', [round(v, 4) for v in goal]))
        return Plan('j', [s, list(goal)]), ''

    def execute(self, plan):
        self.q = list(plan.points[-1])
        self.log.append(('exec',))
        return True, ''

    def gripper(self, v):
        self.g = v
        self.log.append(('grip', v))
        return True, ''

    def cartesian(self, pos, quat, start):
        return Plan('c', [start or self.q, self.compute_ik(pos, quat, None)]), 1.0, ''

    def set_executor_profile(self, p): return True
    def display(self, plans, timeline=None): self.log.append(('display', len(plans)))


def make(tmp_path, state='idle'):
    ghosts = []
    c = Fake()
    st = {'v': state}
    t = TeachController(c, CFG, str(tmp_path / 'p.yaml'), log=lambda *_: None,
                        publish_virtual=lambda q, g: ghosts.append((list(q), g)),
                        send_jog=c.send_jog, jog_state=lambda: st['v'], clock=c.clock, sleep=c.sleep)
    t.st = st
    return c, t, ghosts


class _Check:
    def __init__(self, c):
        self.c = c

    def __call__(self, q, g=None):
        if self.c.collide is None:
            return None, 'không có dịch vụ'
        return (False, 'va chạm: link_6 – rc5_pick_table') if self.c.collide(q) else (True, '')


def test_virtual_mode_moves_only_ghost(tmp_path):
    c, t, ghosts = make(tmp_path)
    t.copy_real_to_virtual()
    t.jog_joint(1, 5.0)
    t.jog_cart(dz=-0.05)
    assert not any(e[0] == 'exec' for e in c.log)              # robot thật không chạy
    assert c.q == [0.0, 0.3, 0.2, 0.0, 0.8, 0.2]
    assert ghosts[-1][0][2] == pytest.approx(0.15)             # z giảm 5 cm -> q3 = 0.15 theo FK giả
    assert t.qv[1] == pytest.approx(0.3 + math.radians(5.0))


def test_real_mode_step_streams_jog_and_records_real_pose(tmp_path):
    c, t, _ = make(tmp_path)
    t.set_mode('real')
    t.jog_cart(dx=0.02)
    assert not any(e[0] in ('plan', 'exec') for e in c.log)    # bước nhỏ đi qua jog, không qua MoveIt
    assert c.q[0] == pytest.approx(0.02, abs=math.radians(0.3)) and c.jog[-1] is None
    t.record_free()
    t.record_line()
    t.gripper('close')
    t.record_gripper('close')
    steps = P.load(t.path)['steps']
    assert [s['type'] for s in steps] == ['joints', 'line', 'gripper']
    assert steps[1]['pos'][0] == pytest.approx(0.02, abs=0.006)
    assert c.g == CFG['gripper']['close']


def test_virtual_gripper_and_yaw_jog_and_point_down(tmp_path):
    c, t, ghosts = make(tmp_path)
    t.gripper('close')
    assert ghosts[-1][1] == CFG['gripper']['close'] and c.g == 1.4
    t.copy_real_to_virtual()
    t.jog_cart(dyaw_deg=10)
    assert t.qv[5] == pytest.approx(0.2 + math.radians(10), abs=1e-6)
    t.point_down()
    assert t.qv[5] == pytest.approx(0.2 + math.radians(10), abs=1e-6)


def test_limits_and_ik_failure_raise(tmp_path):
    c, t, _ = make(tmp_path)
    t.copy_real_to_virtual()
    with pytest.raises(TeachError, match='J2'):
        t.jog_joint(1, 200.0)
    with pytest.raises(TeachError, match='IK'):
        t.jog_cart(dz=-1.0)


def test_replay_virtual_is_dry_run_from_ghost_and_stop_works(tmp_path):
    c, t, _ = make(tmp_path)
    t.copy_real_to_virtual()
    t.record_free()
    t.jog_joint(0, 10.0)
    t.record_free()
    t.replay(real=False)
    assert ('display', 2) in c.log and not any(e[0] == 'exec' for e in c.log)
    t.replay(real=True)
    assert sum(1 for e in c.log if e[0] == 'exec') == 2


def test_stop_flag_aborts_real_replay(tmp_path):
    c, t, _ = make(tmp_path)
    t.copy_real_to_virtual()
    t.record_free()
    t.record_free()

    orig = c.execute

    def exec_then_stop(plan):
        t.stop_flag.set()
        return orig(plan)
    c.execute = exec_then_stop
    with pytest.raises(TeachError, match='dừng'):
        t.replay(real=True)
    assert sum(1 for e in c.log if e[0] == 'exec') == 1


def test_undo_and_open(tmp_path):
    c, t, _ = make(tmp_path)
    with pytest.raises(TeachError):
        t.undo()
    t.record_wait(1.0)
    t.undo()
    assert t.prog['steps'] == []
    t.open_program(str(tmp_path / 'other.yaml'))
    assert t.prog['name'] == 'other'


def tick(t, c, n, dt=0.05):
    for _ in range(n):
        c.sleep(dt)
        t.jog_tick(dt)


def test_hold_jog_virtual_joint_and_cart(tmp_path):
    c, t, ghosts = make(tmp_path)
    t.copy_real_to_virtual()
    t.set_speed(30)                                   # 9°/s, 30 mm/s
    t.jog_begin('joint', 1, +1)
    tick(t, c, 10)                                    # 0.5 s
    t.jog_end()
    assert t.qv[1] == pytest.approx(0.3 + math.radians(4.5), abs=1e-6)
    t.jog_begin('cart', 2, -1)
    tick(t, c, 10)
    t.jog_end()
    assert t.qv[2] == pytest.approx(0.2 - 0.015, abs=1e-6)  # z giảm 15 mm -> q3 theo FK giả
    assert c.jog == [] and not any(e[0] == 'exec' for e in c.log)
    assert c.q == [0.0, 0.3, 0.2, 0.0, 0.8, 0.2]


def test_hold_jog_real_streams_and_waits_for_slow_robot(tmp_path):
    c, t, ghosts = make(tmp_path)
    t.set_mode('real')
    t.set_speed(100)                                  # 30°/s
    c.robot_speed = math.radians(5.0)                 # robot chậm: 5°/s
    t.jog_begin('joint', 0, +1)
    tick(t, c, 40)                                    # 2 s
    lead = t.qv[0] - c.q[0]
    assert lead <= t.max_ahead + math.radians(30) * 0.05 + 1e-9   # đích không bỏ xa robot
    assert c.q[0] > math.radians(7.0)
    t.jog_end()
    assert c.jog[-1] is None and ghosts[-1][0][0] == pytest.approx(t.qv[0])


def test_hold_jog_stops_at_limit_and_collision(tmp_path):
    c, t, _ = make(tmp_path)
    t.copy_real_to_virtual()
    c.check_state = _Check(c)
    c.collide = lambda q: q[0] > 0.1
    t.set_speed(100)
    t.jog_begin('joint', 0, +1)
    with pytest.raises(TeachError, match='va chạm'):
        tick(t, c, 20)
    t.jog_end()
    assert t.qv[0] <= 0.1                             # dừng trước chỗ va chạm
    c.collide = None
    t.qv[3] = t.hi[3] - 0.001
    t.jog_begin('joint', 3, +1)
    with pytest.raises(TeachError, match='giới hạn'):
        tick(t, c, 5)
    t.jog_end()
    assert t.qv[3] == pytest.approx(t.hi[3])


def test_real_jog_reports_executor_error_after_grace(tmp_path):
    c, t, _ = make(tmp_path, state='lỗi: bộ chạy đang TẮT (bấm "Bật robot thật" trên bảng dạy)')
    t.set_mode('real')
    c.robot_speed = 0.0
    t.jog_begin('joint', 0, +1)
    tick(t, c, 2)                                     # trong thời gian chờ: chưa tin báo lỗi cũ
    with pytest.raises(TeachError, match='TẮT'):
        tick(t, c, 10)
    t.jog_end()
    with pytest.raises(TeachError, match='TẮT'):
        t.step('joint', 0, +1, 1.0)
    assert c.jog[-1] is None


def test_record_refused_in_collision(tmp_path):
    c, t, _ = make(tmp_path)
    t.copy_real_to_virtual()
    c.check_state = _Check(c)
    c.collide = lambda q: True
    with pytest.raises(TeachError, match='không ghi'):
        t.record_free()
    assert t.check_ghost() and not t.ghost_ok and 'link_6' in t.ghost_msg


def test_edit_program_insert_move_overwrite_delete_goto(tmp_path):
    c, t, _ = make(tmp_path)
    t.copy_real_to_virtual()
    t.record_free()                                   # 1
    t.step('joint', 0, +1, 10)
    t.record_free()                                   # 2
    t.record_wait(2.0)                                # 3
    t.select(0)
    t.record_gripper('close')                         # chèn sau bước 1
    assert [s['type'] for s in t.prog['steps']] == ['joints', 'gripper', 'joints', 'wait']
    assert t.cursor == 1
    t.move_step(1, +1)
    assert [s['type'] for s in t.prog['steps']] == ['joints', 'joints', 'gripper', 'wait'] and t.cursor == 2
    t.goto_step(0)
    assert t.qv[0] == pytest.approx(0.0, abs=1e-6)
    t.step('joint', 4, -1, 5)
    t.overwrite_step(0)
    assert t.prog['steps'][0]['deg'][4] == pytest.approx(math.degrees(0.8) - 5, abs=1e-3)
    with pytest.raises(TeachError, match='ghi đè'):
        t.overwrite_step(3)
    t.delete_step(1)
    assert [s['type'] for s in P.load(t.path)['steps']] == ['joints', 'gripper', 'wait'] and t.cursor == 0
    t.goto_step(1)
    assert t.gv == CFG['gripper']['close']


def test_real_jog_without_executor_reports_no_reply(tmp_path):
    c, t, _ = make(tmp_path)              # trạng thái jog luôn 'idle', robot không nhúc nhích
    t.set_mode('real')
    c.robot_speed = 0.0
    t.jog_begin('joint', 0, +1)
    with pytest.raises(TeachError, match='không nhận lệnh jog'):
        tick(t, c, 40)
    t.jog_end()
    with pytest.raises(TeachError, match='không nhận lệnh jog'):
        t.step('joint', 0, +1, 1.0)
