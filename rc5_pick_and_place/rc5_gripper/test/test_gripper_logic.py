"""Test logic kẹp (không cần ROS, không cần servo): cd rc5_gripper && python3 -m pytest test"""
import pytest

from rc5_gripper.gripper_logic import GripperMap, MoveWatcher, parse_command


def test_map_endpoints():
    m = GripperMap(1000, 3000, 1.48353, 0.087266)
    assert m.rad_to_ticks(1.48353) == 1000
    assert m.rad_to_ticks(0.087266) == 3000
    assert m.ticks_to_rad(1000) == pytest.approx(1.48353)
    assert m.ticks_to_rad(3000) == pytest.approx(0.087266)


def test_map_midpoint_and_roundtrip():
    m = GripperMap(1000, 3000, 1.48353, 0.087266)
    mid = (1.48353 + 0.087266) / 2
    assert m.rad_to_ticks(mid) == 2000
    for t in (1000, 1234, 2000, 2999, 3000):
        assert m.rad_to_ticks(m.ticks_to_rad(t)) == t


def test_map_clamps_outside_travel():
    m = GripperMap(1000, 3000, 1.48353, 0.087266)
    assert m.rad_to_ticks(5.0) == 1000       # vượt mức mở
    assert m.rad_to_ticks(-1.0) == 3000      # vượt mức đóng


def test_map_reversed_ticks():
    m = GripperMap(3000, 1000, 1.48353, 0.087266)   # servo lắp ngược chiều
    assert m.rad_to_ticks(1.48353) == 3000 and m.rad_to_ticks(0.087266) == 1000


def test_map_rejects_degenerate():
    with pytest.raises(ValueError):
        GripperMap(1000, 1000)
    with pytest.raises(ValueError):
        GripperMap(1000, 3000, 1.0, 1.0)


def test_watcher_reached():
    w = MoveWatcher(3000, now=0.0)
    assert w.update(1000, 0.1) == 'moving'
    assert w.update(2000, 0.3) == 'moving'
    assert w.update(2990, 0.8) == 'reached'


def test_watcher_stalled_on_object():
    w = MoveWatcher(3000, now=0.0, stall_s=0.5, grace_s=0.4)
    seq = [(1000, 0.1), (2000, 0.3), (2400, 0.5), (2400, 0.7), (2401, 0.9), (2400, 1.1)]
    res = [w.update(t, n) for t, n in seq]
    assert res[:4] == ['moving'] * 4
    assert res[-1] == 'stalled'


def test_watcher_no_stall_during_grace():
    w = MoveWatcher(3000, now=0.0, stall_s=0.5, grace_s=0.4)
    assert w.update(1000, 0.0) == 'moving'
    assert w.update(1000, 0.3) == 'moving'      # servo chưa kịp chạy, chưa tính là kẹt


def test_watcher_timeout():
    w = MoveWatcher(3000, now=0.0, stall_s=100.0, timeout_s=2.0)
    assert w.update(1000, 0.5) == 'moving'
    for i in range(1, 30):                       # vẫn nhích chậm, không bị coi là kẹt
        r = w.update(1000 + 10 * i, 0.5 + 0.1 * i)
    assert r == 'timeout'


def test_parse_command():
    m = GripperMap(1000, 3000, 1.48353, 0.087266)
    assert parse_command('open', m) == 1000
    assert parse_command(' CLOSE ', m) == 3000
    assert parse_command('0.8', m) == m.rad_to_ticks(0.8)
    assert parse_command('mở', m) is None


def test_measured_travel_stays_in_urdf_limits():
    """Hành trình đo ngày 12/12 (chặn 11..1006): mọi vị trí đọc được đều ra rad trong giới hạn URDF."""
    m = GripperMap(990, 25, 1.48353, 0.087266)
    for t in (0, 11, 218, 622, 1006, 3000, 4095):
        assert 0.087266 - 1e-9 <= m.ticks_to_rad(t) <= 1.48353 + 1e-9
    assert m.rad_to_ticks(1.48353) == 990 and m.rad_to_ticks(0.087266) == 25
    assert m.outside_travel(500) == 0 and m.outside_travel(1006) == 16 and m.outside_travel(11) == 14


def test_toward_close_both_directions():
    assert GripperMap(990, 25).toward_close(500, 40) == 460
    assert GripperMap(990, 25).toward_close(40, 40) == 25          # không vượt đích đóng
    assert GripperMap(1000, 3000).toward_close(2400, 40) == 2440


def test_error_text():
    from rc5_gripper.gripper_logic import ERR_PROTECT, error_text
    assert error_text(0) == ''
    assert 'quá tải' in error_text(32) and 32 & ERR_PROTECT
    assert error_text(4 | 32) == 'quá nhiệt, quá tải'
