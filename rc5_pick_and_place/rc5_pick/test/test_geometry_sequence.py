import math

import pytest

from rc5_pick.geometry import (back_off, matrix_from_quat, quat_from_matrix, tilt_from_down,
                               top_down_rotation, wrap_pi, yaw_candidates, yaw_of)
from rc5_pick.sequence import DEFAULTS, build_steps, merge, target


def close(a, b, tol=1e-9):
    return all(abs(x - y) < tol for x, y in zip(a, b))


def test_top_down_axes():
    R = top_down_rotation(0.0)
    assert close([R[0][2], R[1][2], R[2][2]], [0, 0, -1])      # z_tcp chúc xuống
    assert close([R[0][0], R[1][0], R[2][0]], [1, 0, 0])       # x_tcp trùng X khi yaw = 0
    R = top_down_rotation(math.pi / 2)
    assert close([R[0][0], R[1][0], R[2][0]], [0, 1, 0])
    assert tilt_from_down(R) == pytest.approx(0.0, abs=1e-7)
    assert yaw_of(R) == pytest.approx(math.pi / 2)


@pytest.mark.parametrize('yaw', [0.0, 0.3, -2.0, math.pi, 3.0])
def test_quat_roundtrip(yaw):
    R = top_down_rotation(yaw)
    q = quat_from_matrix(R)
    assert sum(v * v for v in q) == pytest.approx(1.0)
    R2 = matrix_from_quat(q)
    for i in range(3):
        assert close(R[i], R2[i], 1e-9)


def test_back_off_is_above_for_top_down():
    assert close(back_off([0.1, 0.5, 0.05], top_down_rotation(0.7), 0.12), [0.1, 0.5, 0.17])


def test_yaw_candidates_and_wrap():
    a, b = yaw_candidates(math.radians(170))
    assert a == pytest.approx(math.radians(170)) and b == pytest.approx(math.radians(-10))
    assert wrap_pi(3 * math.pi) == pytest.approx(math.pi)


def test_build_steps_order_and_offsets():
    cfg = merge(DEFAULTS, {'pick': {'x': 0.0, 'y': 0.55, 'z': 0.05}, 'approach_dist': 0.1, 'lift_dist': 0.15})
    steps = build_steps(cfg)
    assert [s.kind for s in steps] == ['gripper', 'joints', 'pose', 'cartesian', 'gripper', 'cartesian',
                                       'pose', 'cartesian', 'gripper', 'cartesian', 'joints']
    assert close(steps[2].data['pos'], [0.0, 0.55, 0.15])        # trên vật 10 cm
    assert close(steps[3].data['pos'], [0.0, 0.55, 0.05])        # điểm gắp
    assert close(steps[5].data['pos'], [0.0, 0.55, 0.20])        # nhấc 15 cm
    assert steps[4].data == pytest.approx(DEFAULTS['gripper']['close'])
    assert [s.kind for s in build_steps(cfg, only='pick')][-1] == 'cartesian'
    assert build_steps(cfg, only='place')[0].kind == 'pose'
    sw = build_steps(cfg, swap=True)
    assert close(sw[3].data['pos'], target(cfg['place'])['pos'])


def test_merge_keeps_defaults():
    cfg = merge(DEFAULTS, {'cartesian': {'min_fraction': 0.9}})
    assert cfg['cartesian']['min_fraction'] == 0.9 and cfg['cartesian']['max_step'] == 0.005
    with pytest.raises(ValueError):
        target({'x': 0, 'y': 0})
