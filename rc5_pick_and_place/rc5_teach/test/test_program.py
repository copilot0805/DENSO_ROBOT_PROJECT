import math
import os
import sys

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', '..', 'rc5_pick'))

from rc5_pick.runner import Plan, Runner  # noqa: E402
from rc5_pick.sequence import DEFAULTS, merge  # noqa: E402
from rc5_teach import program as P  # noqa: E402

CFG = merge(DEFAULTS, {})
Q = [0.1, -0.2, 1.5, 0.0, 0.8, -0.3]


def make_prog():
    prog = P.new_program('demo')
    P.add_joints(prog, Q)
    P.add_line(prog, (0.0, 0.6, 0.15), (1.0, 0.0, 0.0, 0.0), Q)
    P.add_gripper(prog, 'close')
    P.add_wait(prog, 0.5)
    P.add_gripper(prog, 0.8)
    return prog


def test_roundtrip(tmp_path):
    prog = make_prog()
    path = str(tmp_path / 'sub' / 'demo.yaml')
    P.save(prog, path)
    back = P.load(path)
    assert back['steps'] == prog['steps'] and back['name'] == 'demo'
    assert [s['type'] for s in back['steps']] == ['joints', 'line', 'gripper', 'wait', 'gripper']
    assert back['steps'][0]['deg'][2] == pytest.approx(math.degrees(1.5), abs=1e-3)
    assert not os.path.exists(path + '.tmp')


def test_resolve():
    assert P.resolve('demo') == os.path.join(P.default_dir(), 'demo.yaml')
    assert P.resolve('/tmp/x.yaml') == '/tmp/x.yaml'


@pytest.mark.parametrize('bad, msg', [
    ({'steps': [{'type': 'fly'}]}, 'type'),
    ({'steps': [{'type': 'joints', 'deg': [0, 0, 0]}]}, '6 góc'),
    ({'steps': [{'type': 'line', 'deg': [0] * 6, 'pos': [0, 0, 0], 'quat': [0, 0, 0, 2]}]}, 'chuẩn hoá'),
    ({'steps': [{'type': 'gripper', 'value': 'half'}]}, 'open, close'),
    ({'steps': [{'type': 'wait', 'sec': 0}]}, 'sec'),
    ({'format': 2, 'steps': []}, 'format'),
])
def test_validate_errors(bad, msg):
    with pytest.raises(ValueError, match=msg):
        P.validate(bad)


def test_to_steps_mapping():
    steps = P.to_steps(make_prog(), CFG)
    assert [s.kind for s in steps] == ['joints', 'cartesian', 'gripper', 'wait', 'gripper']
    assert steps[0].data == pytest.approx(Q, abs=1e-4)
    assert steps[1].data['quat'] == [1.0, 0.0, 0.0, 0.0]
    assert steps[2].data == CFG['gripper']['close'] and steps[4].data == 0.8
    assert steps[3].data == 0.5


class Fake:
    def __init__(self):
        self.q = [0.0, 0.0, 1.57, 0.0, 1.57, 0.0]
        self.log = []

    def current_arm(self): return list(self.q)
    def current_gripper(self): return 0.6

    def _interp(self, a, b):
        return [[x + (y - x) * k / 10 for x, y in zip(a, b)] for k in range(11)]

    def plan_joints(self, goal, start):
        return Plan('j', self._interp(start or self.q, goal)), ''

    def cartesian(self, pos, quat, start):
        self.log.append(('cart', tuple(pos), tuple(quat)))
        return Plan('c', self._interp(start or self.q, [0.0, 0.3, 1.4, 0.0, 0.9, 0.0])), 1.0, ''

    def execute(self, plan):
        self.q = plan.points[-1]
        self.log.append(('exec', plan.msg))
        return True, ''

    def gripper(self, v):
        self.log.append(('grip', v))
        return True, ''

    def set_executor_profile(self, p): return True
    def display(self, plans, timeline=None): self.log.append(('display', len(plans)))


def test_replay_through_runner_uses_taught_orientation_and_waits():
    c, slept = Fake(), []
    Runner(c, CFG, confirm=False, log=lambda *_: None, sleep=slept.append).run(P.to_steps(make_prog(), CFG))
    assert ('cart', (0.0, 0.6, 0.15), (1.0, 0.0, 0.0, 0.0)) in c.log
    assert [e[0] for e in c.log if e[0] != 'cart'] == ['exec', 'exec', 'grip', 'grip']
    assert slept == [0.5]


def test_replay_dry_run_skips_wait_and_gripper():
    c, slept = Fake(), []
    Runner(c, CFG, dry_run=True, log=lambda *_: None, sleep=slept.append).run(P.to_steps(make_prog(), CFG))
    assert slept == [] and ('display', 2) in c.log and not any(e[0] in ('exec', 'grip') for e in c.log)
