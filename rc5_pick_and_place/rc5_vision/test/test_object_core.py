"""Test hàm thuần M6 (không cần ROS): python3 -m pytest -q test/test_object_core.py"""
import math

import numpy as np
import pytest

from rc5_vision.kabsch import R_from_quat, Rz, quat_from_R
from rc5_vision.object_core import ObjectFilter, object_quat, tag_to_object


def Rx(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[1.0, 0.0, 0.0], [0.0, c, -s], [0.0, s, c]])


def tag_q(yaw, tilt_deg=0.0):
    return quat_from_R(Rz(yaw) @ Rx(math.radians(tilt_deg)))


def test_flat_tag_center_half_height():
    center, yaw, tilt = tag_to_object([0.1, 0.6, 0.05], tag_q(0.0), 0.05)
    assert np.allclose(center, [0.1, 0.6, 0.025])
    assert tilt == pytest.approx(0.0, abs=1e-6)


@pytest.mark.parametrize('deg', [0.0, 90.0, -170.0])
def test_yaw(deg):
    _, yaw, tilt = tag_to_object([0, 0, 0], tag_q(math.radians(deg)), 0.05)
    assert math.degrees(yaw) == pytest.approx(deg, abs=1e-6)
    assert tilt == pytest.approx(0.0, abs=1e-6)


def test_object_quat_is_rz():
    for deg in (0.0, 90.0, -170.0):
        assert np.allclose(R_from_quat(object_quat(math.radians(deg))), Rz(math.radians(deg)))


def test_tilt_20_not_graspable():
    center, yaw, tilt = tag_to_object([0, 0.6, 0.05], tag_q(0.3, 20.0), 0.05)
    assert tilt == pytest.approx(20.0, abs=1e-6)
    f = ObjectFilter()
    f.add(1.0, center, yaw, tilt)
    assert f.result(1.0)[3] is False


def test_flat_graspable():
    f = ObjectFilter()
    f.add(1.0, [0, 0.6, 0.025], 0.0, 3.0)
    assert f.result(1.05)[3] is True


def test_median_rejects_5cm_jump():
    f = ObjectFilter()
    c = np.array([0.1, 0.6, 0.025])
    for k in range(5):
        f.add(1.0 + 0.1 * k, c + (np.array([0.05, 0, 0]) if k == 2 else 0), 0.0, 0.0)
    center, *_ = f.result(1.45)
    assert np.allclose(center, c)


def test_yaw_median_around_pi():
    f = ObjectFilter()
    for k, deg in enumerate([179.0, -179.0, 178.0, -178.0, 180.0]):
        f.add(1.0 + 0.05 * k, [0, 0, 0], math.radians(deg), 0.0)
    yaw = f.result(1.25)[1]
    assert abs(abs(math.degrees(yaw)) - 180.0) < 1.5    # quanh ±180°, không về ~0°


def test_old_and_duplicate_dropped():
    f = ObjectFilter(window=5, max_age=0.5)
    assert f.add(1.0, [0, 0, 0], 0.0, 0.0)
    assert not f.add(1.0, [1, 1, 1], 0.0, 0.0)          # trùng stamp
    assert len(f) == 1
    f.add(1.4, [0.1, 0, 0], 0.0, 0.0)
    center, _, _, _, age = f.result(1.6)                 # số đo t=1.0 đã cũ 0,6 s
    assert len(f) == 1 and np.allclose(center, [0.1, 0, 0])
    assert age == pytest.approx(0.2)
    assert f.result(2.0) is None                         # hết số đo


def test_window_keeps_5():
    f = ObjectFilter(window=5, max_age=10.0)
    for k in range(8):
        f.add(float(k) * 0.01, [k, 0, 0], 0.0, 0.0)
    assert len(f) == 5
    center = f.result(0.1)[0]
    assert center[0] == pytest.approx(5.0)               # trung vị của 3..7
