"""Test jog liên tục (giữ nút) với robot ảo mô phỏng hàng đợi DRIVEA @P của RC5."""
from rc5_control.jog_follower import JogFollower
from rc5_control.path_follower import linf
from rc5_control.sim_robot import SimRobot

DT = 0.02


def run(jf, robot, t0, t1, target_fn, sent, stop_at=None):
    """Chạy vòng 50 Hz như timer của node. target_fn(t) -> đích (bảng dạy phát 20 Hz) hoặc None."""
    t = t0
    k = 0
    while t < t1:
        if stop_at is not None and t >= stop_at:
            jf.stop()
        elif k % 2 == 0:                       # bảng dạy phát 20 lần/s
            tgt = target_fn(t)
            if tgt is not None:
                jf.set_target(tgt, t)
        robot.step(DT)
        jf.on_feedback(robot.q, t)
        p = jf.next_target(robot.q, t)
        if p is not None:
            sent.append((t, p, list(robot.q)))
            robot.push(p)
        t += DT
        k += 1
    return t


def test_follow_moving_target_no_backward_and_stops_within_lead():
    robot = SimRobot([0.0] * 6, speed_deg_s=40.0)
    jf = JogFollower(lead_deg=2.0, max_inflight=3, min_step_deg=0.5)
    sent = []
    v = 10.0
    run(jf, robot, 0.0, 2.0, lambda t: [v * t, 0, 0, 0, 0, 0], sent)
    j1 = [p[0] for _, p, _ in sent]
    assert all(b >= a for a, b in zip(j1, j1[1:])), 'điểm gửi đi phải tăng dần (không giật lùi)'
    assert 17.0 < robot.q[0] < 20.5                      # bám kịp đích 10°/s
    for _, p, q in sent:
        assert linf(p, q) <= 2.0 + 1e-6                   # không gửi xa hơn lead
    q_stop = robot.q[0]
    run(jf, robot, 2.0, 4.0, lambda t: None, sent, stop_at=2.0)
    assert jf.idle()
    assert robot.q[0] - q_stop <= 2.0 + 1e-6              # thả nút: trượt thêm không quá lead


def test_slow_robot_queue_bounded_and_short_overshoot():
    robot = SimRobot([0.0] * 6, speed_deg_s=4.0)          # robot chậm hơn lệnh 20°/s
    jf = JogFollower(lead_deg=2.0, max_inflight=3, min_step_deg=0.5)
    sent = []
    run(jf, robot, 0.0, 3.0, lambda t: [20.0 * t, 0, 0, 0, 0, 0], sent)
    assert len(jf.inflight) <= 3
    q_stop = robot.q[0]
    run(jf, robot, 3.0, 5.0, lambda t: None, sent, stop_at=3.0)
    assert jf.idle() and robot.q[0] - q_stop <= 2.0 + 1e-6
    assert robot.q[0] < 15.0                              # không chạy theo đích 60° đã "bỏ xa"


def test_small_tap_sent_once_after_settle_no_flood():
    robot = SimRobot([10.0, 0, 0, 0, 0, 0], speed_deg_s=40.0)
    jf = JogFollower(lead_deg=2.0, min_step_deg=0.5, settle_s=0.15)
    sent = []
    run(jf, robot, 0.0, 2.0, lambda t: [10.1, 0, 0, 0, 0, 0], sent)
    assert len(sent) == 1 and abs(sent[0][1][0] - 10.1) < 1e-9 and sent[0][0] >= 0.15
    assert abs(robot.q[0] - 10.1) < 0.05


def test_already_at_target_sends_nothing_and_reverse_works():
    robot = SimRobot([5.0, 1, 2, 3, 4, 5], speed_deg_s=40.0)
    jf = JogFollower()
    sent = []
    run(jf, robot, 0.0, 0.5, lambda t: [5.0, 1, 2, 3, 4, 5], sent)
    assert sent == []
    # đi lên 3° rồi người dùng bấm chiều ngược lại về 0
    run(jf, robot, 0.5, 2.0, lambda t: [8.0, 1, 2, 3, 4, 5], sent)
    run(jf, robot, 2.0, 4.0, lambda t: [0.0, 1, 2, 3, 4, 5], sent)
    assert abs(robot.q[0]) < 0.3


def test_stalled_when_robot_does_not_move():
    jf = JogFollower()
    jf.set_target([3, 0, 0, 0, 0, 0], 0.0)
    cur = [0.0] * 6
    assert jf.next_target(cur, 0.0) is not None
    jf.on_feedback(cur, 1.0)
    assert not jf.stalled(1.0, 3.0)
    jf.on_feedback(cur, 3.5)
    assert jf.stalled(3.5, 3.0)
