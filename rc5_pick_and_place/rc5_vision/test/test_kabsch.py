"""Test hàm thuần M5 (không cần ROS): python3 -m pytest -q test/test_kabsch.py"""
import math

import numpy as np
import pytest

from rc5_vision.kabsch import (R_from_quat, Rz, corners_in_base_flat, corners_in_cam, kabsch,
                               quat_from_R, quat_mean, residuals, rms, rot_angle_deg, solve_pedestal,
                               tool_point)


def random_R(rng):
    q = rng.normal(size=4)
    return R_from_quat(q / np.linalg.norm(q))


def test_quat_roundtrip():
    rng = np.random.default_rng(0)
    for _ in range(50):
        R = random_R(rng)
        assert np.allclose(R_from_quat(quat_from_R(R)), R, atol=1e-9)


def test_kabsch_exact():
    rng = np.random.default_rng(1)
    R, t = random_R(rng), rng.normal(size=3)
    P = rng.uniform(-0.3, 0.3, size=(10, 3)) + [0, 0, 0.8]
    Q = P @ R.T + t
    R2, t2 = kabsch(P, Q)
    assert np.allclose(R2, R, atol=1e-9) and np.allclose(t2, t, atol=1e-9)
    assert np.isclose(np.linalg.det(R2), 1.0)


def test_kabsch_noise_and_rms():
    rng = np.random.default_rng(2)
    R, t = random_R(rng), np.array([0.1, 1.2, 0.6])
    P = rng.uniform(-0.25, 0.25, size=(12, 3)) + [0, 0, 0.75]
    Q = P @ R.T + t + rng.normal(scale=0.002, size=(12, 3))   # nhiễu 2 mm mỗi trục
    R2, t2 = kabsch(P, Q)
    e = residuals(R2, t2, P, Q)
    assert rms(e) < 0.005
    assert rot_angle_deg(R, R2) < 1.0 and np.linalg.norm(t - t2) < 0.01


def test_coplanar_ok_collinear_rejected():
    rng = np.random.default_rng(3)
    R, t = random_R(rng), rng.normal(size=3)
    P = np.c_[rng.uniform(-0.2, 0.2, size=(6, 2)), np.zeros(6)]          # chung một mặt phẳng: vẫn giải được
    R2, _ = kabsch(P, P @ R.T + t)
    assert np.allclose(R2, R, atol=1e-9)
    L = np.outer(np.linspace(0, 1, 5), [1.0, 2.0, 0.5])                    # thẳng hàng: phải báo lỗi
    with pytest.raises(ValueError):
        kabsch(L, L @ R.T + t)


def test_quat_mean_sign_flip():
    q = np.array(quat_from_R(Rz(0.3)))
    m = quat_mean([q, -q, q])
    assert np.allclose(np.abs(np.dot(m, q)), 1.0, atol=1e-9)


def _fake_pedestal(rng, true_yaws_deg, noise=0.0):
    """Tạo tag trên bệ + camera giả; trả về list tag như m5_solve tạo, và T_base_cam thật."""
    # camera nhìn xiên xuống, cách bệ ~0,7 m
    R_bc = R_from_quat(quat_from_R(Rz(math.radians(200)) @ np.array(
        [[1, 0, 0], [0, math.cos(2.4), -math.sin(2.4)], [0, math.sin(2.4), math.cos(2.4)]])))
    t_bc = np.array([0.05, 0.85, 0.45])
    centers = [np.array([-0.075, 0.255, 0.0]), np.array([0.075, 0.255, 0.0]), np.array([0.0, 0.16, 0.0])]
    tags = []
    for c, yd in zip(centers, true_yaws_deg):
        R_bt = Rz(math.radians(yd))                                  # tag nằm phẳng, mặt in hướng lên
        R_ct = R_bc.T @ R_bt
        t_ct = R_bc.T @ (c - t_bc) + rng.normal(scale=noise, size=3)
        tags.append({'t_cam': t_ct, 'q_cam': np.array(quat_from_R(R_ct)), 'size': 0.05, 'center_base': c})
    return tags, R_bc, t_bc


@pytest.mark.parametrize('yaws', [(0, 0, 0), (90, 180, 270), (270, 0, 90)])
def test_pedestal_finds_yaw_and_pose(yaws):
    rng = np.random.default_rng(4)
    tags, R_bc, t_bc = _fake_pedestal(rng, yaws)
    R, t, e, got, second = solve_pedestal(tags)
    assert list(got) == list(yaws)
    assert np.allclose(R, R_bc, atol=1e-6) and np.allclose(t, t_bc, atol=1e-6)
    assert rms(e) < 1e-6 and second > 0.005                         # tổ hợp sai hướng lệch rõ (> 5 mm)


def test_pedestal_with_noise():
    rng = np.random.default_rng(5)
    tags, R_bc, t_bc = _fake_pedestal(rng, (0, 90, 0), noise=0.002)
    R, t, e, got, second = solve_pedestal(tags)
    assert list(got) == [0, 90, 0]
    assert np.linalg.norm(t - t_bc) < 0.02 and rms(e) < second


def test_corner_helpers_consistent():
    c = np.array([0.1, 0.2, 0.0])
    Qb = corners_in_base_flat(c, 0.05, 0.0)
    assert np.allclose(Qb.mean(axis=0), c)
    Pc = corners_in_cam([0, 0, 0.5], quat_from_R(np.eye(3)), 0.05)
    assert np.allclose(Pc[0], [-0.025, 0.025, 0.5])


def test_tool_point():
    t = np.array([0.1, 0.2, 0.3])
    assert np.allclose(tool_point(t, (0, 0, 0, 1), [0, 0, 0]), t)               # offset 0 -> gốc khung
    assert np.allclose(tool_point(t, (0, 0, 0, 1), [0, 0, 0.05]), [0.1, 0.2, 0.35])
    q = quat_from_R(Rz(math.pi / 2))                                              # quay 90° quanh z
    assert np.allclose(tool_point(t, q, [0.05, 0, 0]), [0.1, 0.25, 0.3])
    q = quat_from_R(np.diag([1.0, -1.0, -1.0]))                                   # chúc xuống: z tool = -z cha
    assert np.allclose(tool_point(t, q, [0, 0, 0.05]), [0.1, 0.2, 0.25])
