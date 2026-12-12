"""Test logic bám quỹ đạo (không cần ROS): pytest rc5_control/test"""
import math
import random

import pytest

from rc5_control.path_follower import (ARM_JOINTS, PathFollower, build_frame, check_limits, linf, order_trajectory)
from rc5_control.sim_robot import SimRobot


# ---------- gói gửi xuống RC5 ----------
def test_build_frame_basic():
    # -10.006 deg -> -1000.6 -> lround = -1001 -> bị kéo về -1000 (không làm tròn ra xa 0)
    assert build_frame([1.5, -2, 0, 10.004, -10.006, 169.0], '\r\n') == '150,-200,0,1000,-1000,16900#27\r\n'


def test_build_frame_never_rounds_away_from_zero():
    f = build_frame([168.999, -168.999, 0.004, -0.004, 0.005, -0.005], '\r')
    body = f.split('#')[0]
    vals = [int(v) for v in body.split(',')]
    assert vals[0] == 16899 and vals[1] == -16899
    assert vals[2] == 0 and vals[3] == 0
    # 0.005 deg*100 = 0.5 -> lround = 1, rồi bị kéo về 0 vì lớn hơn |x|
    assert vals[4] == 0 and vals[5] == 0


def test_build_frame_length_field_matches_body():
    rnd = random.Random(1)
    for _ in range(200):
        q = [rnd.uniform(-190, 190) for _ in range(6)]
        f = build_frame(q, '\r\n')
        body, rest = f.split('#')
        assert int(rest.strip()) == len(body)
        assert len(body.split(',')) == 6


# ---------- chuyển đổi và giới hạn ----------
def test_order_trajectory_reorders_and_converts():
    names = ['joint_6', 'joint_1', 'joint_2', 'joint_3', 'joint_4', 'joint_5']
    pts = [[6, 1, 2, 3, 4, 5]]
    out = order_trajectory(names, [[math.radians(v) for v in p] for p in pts])
    assert out[0] == pytest.approx((1, 2, 3, 4, 5, 6))


def test_order_trajectory_errors():
    with pytest.raises(ValueError):
        order_trajectory(ARM_JOINTS[:5], [[0] * 5])
    with pytest.raises(ValueError):
        order_trajectory(ARM_JOINTS, [[0, 0, 0]])
    with pytest.raises(ValueError):
        order_trajectory(ARM_JOINTS, [[0, 0, 0, 0, 0, float('nan')]])


LO = [-170, -100, -119, -190, -120, -360]
HI = [170, 135, 169, 190, 120, 360]


def test_check_limits():
    assert check_limits([(0, -90, 0, 0, 0, 0)], LO, HI, 5.0) is None
    assert check_limits([(0, -96, 0, 0, 0, 0)], LO, HI, 5.0) is not None
    assert 'joint_2' in check_limits([(0, 0, 0, 0, 0, 0), (0, -96, 0, 0, 0, 0)], LO, HI, 5.0)


# ---------- vòng kín với robot ảo ----------
def run_closed_loop(path, lead=3.5, inflight=3, speed=40.0, hz=50.0, t_max=120.0, min_step=1.0):
    follower = PathFollower(path, lead_deg=lead, max_inflight=inflight, min_step_deg=min_step)
    robot = SimRobot(path[0], speed_deg_s=speed)
    dt = 1.0 / hz
    t = 0.0
    max_in, max_gap = 0, 0.0
    trace = [tuple(robot.q)]
    sent = []
    while t < t_max:
        cur = tuple(robot.q)
        follower.on_feedback(cur, t)
        tgt = follower.next_target(cur, t)
        if tgt is not None:
            max_gap = max(max_gap, linf(tgt, cur))
            robot.push(tgt)
            sent.append(tgt)
        max_in = max(max_in, len(follower.inflight))
        if follower.done():
            break
        assert not follower.stalled(t, 3.0), 'bị kẹt tại t=%.2f' % t
        robot.step(dt)
        trace.append(tuple(robot.q))
        t += dt
    # chạy thêm cho robot dừng hẳn
    for _ in range(int(2 * hz)):
        robot.step(dt)
    return follower, robot, trace, sent, max_in, max_gap, t


def dist_to_polyline(p, poly):
    best = 1e9
    for a, b in zip(poly[:-1], poly[1:]):
        d = [y - x for x, y in zip(a, b)]
        n2 = sum(x * x for x in d)
        s = 0.0 if n2 == 0 else max(0.0, min(1.0, sum((pi - ai) * di for pi, ai, di in zip(p, a, d)) / n2))
        q = [ai + s * di for ai, di in zip(a, d)]
        best = min(best, linf(p, q))
    return best


def test_straight_move_completes_and_respects_gating():
    path = [(0, 0, 0, 0, 0, 0), (60, 0, 0, 0, 0, 0)]
    f, r, trace, sent, max_in, max_gap, t = run_closed_loop(path)
    assert f.done()
    assert linf(r.q, path[-1]) < 0.06
    assert max_in <= 3
    assert max_gap <= 3.5 + 1e-6
    # đi thẳng thật sự: các khớp khác đứng yên
    assert max(abs(s[1]) + abs(s[2]) for s in sent) < 1e-9
    # robot đi hết 60 độ trong thời gian hợp lý (tốc độ 40 độ/s -> khoảng 1.5-3 s)
    assert t < 6.0


def test_many_waypoints_follows_shape():
    rnd = random.Random(7)
    q = [0.0] * 6
    path = [tuple(q)]
    for _ in range(300):  # dày như quỹ đạo TOTG
        q = [x + rnd.uniform(-0.6, 0.6) for x in q]
        path.append(tuple(q))
    f, r, trace, sent, max_in, max_gap, t = run_closed_loop(path)
    assert f.done()
    assert linf(r.q, path[-1]) < 0.06
    assert max_in <= 3 and max_gap <= 3.5 + 1e-6
    worst = max(dist_to_polyline(p, path) for p in trace)
    assert worst < 2.0, 'lệch khỏi đường đi tối đa %.2f độ' % worst


def test_sparse_waypoints_far_apart():
    path = [(0, 0, 0, 0, 0, 0), (30, -20, 10, 0, 0, 0), (-25, 15, -10, 40, -30, 90), (0, 0, 0, 0, 0, 0)]
    f, r, trace, sent, max_in, max_gap, t = run_closed_loop(path)
    assert f.done()
    assert linf(r.q, path[-1]) < 0.06
    assert max_in <= 3 and max_gap <= 3.5 + 1e-6
    worst = max(dist_to_polyline(p, path) for p in trace)
    assert worst < 2.5, 'lệch khỏi đường đi tối đa %.2f độ' % worst


def test_out_and_back_path_is_not_shortcut():
    # đi ra 20 độ rồi quay lại điểm đầu rồi đi tiếp: không được "cắt" vòng
    path = [(0, 0, 0, 0, 0, 0), (20, 0, 0, 0, 0, 0), (0.5, 0, 0, 0, 0, 0), (0.5, 20, 0, 0, 0, 0)]
    f, r, trace, sent, max_in, max_gap, t = run_closed_loop(path)
    assert f.done()
    assert max(s[0] for s in sent) > 19.0        # thực sự đã đi tới 20 độ
    assert linf(r.q, path[-1]) < 0.06


def test_start_point_only_is_done_immediately():
    f = PathFollower([(1, 2, 3, 4, 5, 6)])
    assert f.done()
    assert f.next_target((1, 2, 3, 4, 5, 6), 0.0) is None


def test_final_point_is_exact_after_dedupe():
    path = [(0, 0, 0, 0, 0, 0), (10, 0, 0, 0, 0, 0), (10.001, 0, 0, 0, 0, 0)]
    f = PathFollower(path)
    assert f.goal == (10.001, 0, 0, 0, 0, 0)


def test_holds_when_robot_lags_behind_last_target():
    f = PathFollower([(0,) * 6, (100, 0, 0, 0, 0, 0)], lead_deg=3.5, max_inflight=5)
    cur = (0.0,) * 6
    t1 = f.next_target(cur, 0.0)
    assert t1 is not None and linf(t1, cur) <= 3.5 + 1e-9
    # robot không nhúc nhích: không được gửi điểm xa hơn
    assert f.next_target(cur, 0.02) is None


def test_inflight_limit():
    f = PathFollower([(0,) * 6, (100, 0, 0, 0, 0, 0)], lead_deg=3.5, max_inflight=3)
    cur = [0.0] * 6
    n = 0
    for i in range(10):
        cur[0] += 1.2   # giả lập robot tiến chậm nhưng chưa qua điểm nào
        if f.next_target(tuple(cur), i * 0.02) is not None:
            n += 1
        assert len(f.inflight) <= 3


def test_stall_detection():
    f = PathFollower([(0,) * 6, (50, 0, 0, 0, 0, 0)])
    f.next_target((0.0,) * 6, 0.0)
    assert not f.stalled(1.0, 3.0)
    assert f.stalled(3.5, 3.0)


def test_no_false_stall_when_robot_cuts_corners_with_jitter():
    """Đoạn hạ thẳng (điểm dày ~0,65°), robot đi lướt (blend 1°) và vòng lặp không đồng bộ với robot:
    trước đây sổ sách kẹt 3 điểm "đang chờ" trong khi robot đã dừng ở điểm cuối hàng đợi."""
    import random
    from rc5_control.path_follower import PathFollower
    from rc5_control.sim_robot import SimRobot
    path = [(-29.1, 22.9 + 0.65 * k, 126.0 - 0.06 * k, 0.0, 31.1 - 0.6 * k, -29.1) for k in range(26)]
    for prof in ((1.5, 0.5), (3.5, 1.0)):
        for seed in range(100):
            rnd = random.Random(seed)
            sim = SimRobot(path[0], speed_deg_s=40.0)
            f = PathFollower(path, lead_deg=prof[0], min_step_deg=prof[1])
            t = 0.0
            while not f.done():
                for _ in range(rnd.choice([0, 1, 1, 1, 2, 3])):
                    sim.step(0.02)
                cur = list(sim.q)
                f.on_feedback(cur, t)
                tg = f.next_target(cur, t)
                if tg is not None:
                    sim.push(tg)
                assert not f.stalled(t, 3.0), (prof, seed)
                t += 0.02
                assert t < 20.0
            assert max(abs(a - b) for a, b in zip(sim.q, path[-1])) < 0.3
