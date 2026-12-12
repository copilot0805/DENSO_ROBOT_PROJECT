"""Runner với client giả: IK giả tuyến tính, đường thẳng = nội suy khớp."""
import math

import pytest

from rc5_pick.runner import Plan, Runner, StepError
from rc5_pick.sequence import DEFAULTS, build_steps, merge


class FakeClient:
    def __init__(self, q0=None, ik_yaw_cost=None, fraction=1.0, gripper_after_close=0.6, j5=0.6):
        self.q = list(q0 or [0, 0, math.pi / 2, 0, math.pi / 2, 0])
        self.g = 1.48
        self.fraction = fraction
        self.g_after = gripper_after_close
        self.j5 = j5
        self.log = []
        self.profiles = []
        self.displayed = None
        self.ik_override = {}

    def current_arm(self): return list(self.q)
    def current_gripper(self): return self.g

    def _ik(self, pos, quat):
        # nghiệm giả: J6 phụ thuộc quaternion để hai yaw cho hai nghiệm khác nhau
        yaw_term = math.atan2(quat[2], quat[3]) if abs(quat[3]) > 1e-9 else 1.5
        return [pos[0], 0.3 + pos[1], 1.5 - pos[2], 0.0, self.j5, yaw_term]

    def compute_ik(self, pos, quat, seed):
        self.log.append(('ik', tuple(pos)))
        key = tuple(round(v, 3) for v in pos)
        if key in self.ik_override:
            return self.ik_override[key]
        return self._ik(pos, quat)

    def _interp(self, a, b, n=20):
        return [[x + (y - x) * k / n for x, y in zip(a, b)] for k in range(n + 1)]

    def plan_joints(self, goal, start):
        s = start if start is not None else self.q
        self.log.append(('plan', tuple(goal)))
        return Plan('joint', self._interp(s, goal)), ''

    def cartesian(self, pos, quat, start):
        s = start if start is not None else self.q
        self.log.append(('cart', tuple(pos)))
        return Plan('cart', self._interp(s, self._ik(pos, quat))), self.fraction, ''

    def execute(self, plan):
        self.log.append(('exec', plan.msg))
        self.q = list(plan.points[-1])
        return True, ''

    def gripper(self, v):
        self.log.append(('grip', v))
        self.g = self.g_after if v < 0.5 else v
        return True, ''

    def set_executor_profile(self, prof):
        self.profiles.append(prof['max_lead_deg'])
        return True

    def display(self, plans, timeline=None):
        self.displayed = plans
        self.timeline = timeline


CFG = merge(DEFAULTS, {})


def run(client, dry=False, answers=None, only='all'):
    out = []
    it = iter(answers or [])
    r = Runner(client, CFG, dry_run=dry, confirm=answers is not None, ask=lambda _p: next(it, ''), log=out.append)
    r.run(build_steps(CFG, only=only))
    return out


def test_full_cycle_executes_in_order_and_switches_profiles():
    c = FakeClient()
    out = run(c)
    kinds = [e[0] for e in c.log if e[0] in ('grip', 'exec')]
    assert kinds == ['grip', 'exec', 'exec', 'exec', 'grip', 'exec', 'exec', 'exec', 'grip', 'exec', 'exec']
    assert c.profiles == [1.5, 3.5] * 4            # 4 đoạn thẳng, mỗi đoạn bật rồi trả profile
    assert any('đang giữ vật' in l for l in out)


def test_dry_run_plans_from_previous_end_and_displays():
    c = FakeClient()
    run(c, dry=True)
    assert not any(e[0] in ('grip', 'exec') for e in c.log)
    assert len(c.displayed) == 8                   # 2 joints + 2 pose + 4 cartesian
    assert c.q == [0, 0, math.pi / 2, 0, math.pi / 2, 0]   # robot không bị đụng tới
    for a, b in zip(c.displayed, c.displayed[1:]):
        assert a.points[-1] == b.points[0]          # nối tiếp liên tục


def test_low_fraction_stops_before_executing_cartesian():
    c = FakeClient(fraction=0.6)
    with pytest.raises(StepError, match='60%'):
        run(c)
    assert ('exec', 'cart') not in c.log


def test_wrist_singularity_on_cartesian_stops():
    c = FakeClient(j5=0.02)
    with pytest.raises(StepError, match='kỳ dị'):
        run(c)


def test_limit_violation_stops():
    c = FakeClient()
    c.ik_override[(0.0, 0.55, 0.17)] = [0, math.radians(-99), 1.0, 0, 0.6, 0]
    with pytest.raises(StepError, match='J2'):
        run(c)


def test_no_ik_stops_with_clear_message():
    class NoIK(FakeClient):
        def compute_ik(self, pos, quat, seed): return None
    with pytest.raises(StepError, match='không tìm được IK'):
        run(NoIK())


def test_empty_grasp_warns():
    c = FakeClient(gripper_after_close=0.09)
    out = run(c, only='pick')
    assert any('không có vật' in l for l in out)


def test_confirm_skip_and_quit():
    c = FakeClient()
    with pytest.raises(StepError, match='dừng'):
        run(c, answers=['', 's', 'q'])
    assert [e for e in c.log if e[0] in ('grip', 'exec')] == [('grip', CFG['gripper']['open'])]


def test_yaw_choice_prefers_smaller_wrist_rotation():
    c = FakeClient()
    run(c, dry=True, only='pick')
    iks = [e for e in c.log if e[0] == 'ik']
    assert len(iks) == 2                            # thử cả yaw và yaw + 180°


def test_dry_run_timeline_includes_gripper_events_in_order():
    c = FakeClient()
    run(c, dry=True)
    kinds = [k for k, _ in c.timeline]
    assert kinds == ['grip', 'arm', 'arm', 'arm', 'grip', 'arm', 'arm', 'arm', 'grip', 'arm', 'arm']
    assert c.timeline[4][1] == CFG['gripper']['close']
