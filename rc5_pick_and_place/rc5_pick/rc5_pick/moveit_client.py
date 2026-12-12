"""Client MoveIt cho chuỗi gắp, nói chuyện trực tiếp với các dịch vụ của move_group (không cần moveit_py):

  /compute_ik              (moveit_msgs/srv/GetPositionIK)      IK cho tư thế trên vật
  /check_state_validity    (moveit_msgs/srv/GetStateValidity)   kiểm va chạm một tư thế (bảng dạy)
  /move_action             (moveit_msgs/action/MoveGroup)        lập kế hoạch tự do tới đích khớp (plan_only)
  /compute_cartesian_path  (moveit_msgs/srv/GetCartesianPath)    đường thẳng giữ hướng kẹp
  /execute_trajectory      (moveit_msgs/action/ExecuteTrajectory) chạy quỹ đạo qua arm_controller
  /hand_controller/follow_joint_trajectory                       đóng/mở kẹp
  /apply_planning_scene    (moveit_msgs/srv/ApplyPlanningScene)  thêm mặt bàn (tuỳ chọn)
  <executor>/set_parameters                                      đổi max_lead_deg/min_step_deg cho đoạn Cartesian

Mọi lời gọi chờ kết quả bằng cách thăm dò future; executor ROS quay ở luồng khác (xem pick_place.py).
"""
import math
import time

from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from geometry_msgs.msg import Pose
from moveit_msgs.action import ExecuteTrajectory, MoveGroup
from moveit_msgs.msg import (CollisionObject, Constraints, DisplayTrajectory, JointConstraint,
                             MotionPlanRequest, MoveItErrorCodes, RobotState, RobotTrajectory)
from moveit_msgs.srv import ApplyPlanningScene, GetCartesianPath, GetPositionFK, GetPositionIK, GetStateValidity
from rcl_interfaces.srv import SetParameters
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import JointState
from shape_msgs.msg import SolidPrimitive
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from visualization_msgs.msg import Marker, MarkerArray

from rc5_pick.geometry import quat_from_matrix, top_down_rotation
from rc5_pick.runner import Plan

ARM_JOINTS = ['joint_1', 'joint_2', 'joint_3', 'joint_4', 'joint_5', 'joint_6']
GRIPPER_JOINT = 'gripper_gear_right_joint'
SUCCESS = MoveItErrorCodes.SUCCESS
ERROR_TEXT = {
    -1: 'FAILURE', -2: 'PLANNING_FAILED', -3: 'INVALID_MOTION_PLAN',
    -4: 'CONTROL_FAILED: bộ chạy quỹ đạo báo lỗi, xem log của launch',
    -5: 'UNABLE_TO_AQUIRE_SENSOR_DATA', -6: 'TIMED_OUT', -7: 'PREEMPTED (bị huỷ)',
    -10: 'START_STATE_IN_COLLISION', -12: 'GOAL_IN_COLLISION', -14: 'GOAL_CONSTRAINTS_VIOLATED',
    -16: 'INVALID_GOAL_CONSTRAINTS', -17: 'INVALID_ROBOT_STATE', -21: 'FRAME_TRANSFORM_FAILURE',
    -31: 'NO_IK_SOLUTION',
}


def err_text(code):
    return 'MoveIt mã lỗi %d %s' % (code, ERROR_TEXT.get(code, ''))


def _pose(pos, quat):
    p = Pose()
    p.position.x, p.position.y, p.position.z = (float(v) for v in pos)
    p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w = (float(v) for v in quat)
    return p


def _dur(sec):
    return Duration(sec=int(sec), nanosec=int(round((sec - int(sec)) * 1e9)))


def _to_sec(d):
    return d.sec + d.nanosec * 1e-9


def arm_points(traj):
    """RobotTrajectory -> list cấu hình 6 khớp theo thứ tự ARM_JOINTS."""
    jt = traj.joint_trajectory
    idx = [list(jt.joint_names).index(n) for n in ARM_JOINTS]
    return [[p.positions[i] for i in idx] for p in jt.points]


def ensure_timing(traj, max_vel=0.5):
    """Nếu quỹ đạo chưa có thời gian (mọi time_from_start = 0), gán thời gian theo độ lệch khớp lớn nhất.

    rc5_trajectory_executor không dùng thời gian, nhưng MoveIt/ros2_control cần time_from_start tăng dần.
    """
    pts = traj.joint_trajectory.points
    if len(pts) < 2 or any(_to_sec(p.time_from_start) > 0.0 for p in pts[1:]):
        return traj
    t = 0.0
    for a, b in zip(pts, pts[1:]):
        d = max(abs(x - y) for x, y in zip(a.positions, b.positions))
        t += max(d / max_vel, 0.01)
        b.time_from_start = _dur(t)
        b.velocities = []
        b.accelerations = []
    return traj


class MoveItClient:
    def __init__(self, node, cfg):
        self.node = node
        self.cfg = cfg
        self.frame = cfg['frame']
        pl = cfg['planning']
        self.group = pl['group']
        self.tip = pl['tip']
        cbg = ReentrantCallbackGroup()
        self._move = ActionClient(node, MoveGroup, '/move_action', callback_group=cbg)
        self._exec = ActionClient(node, ExecuteTrajectory, '/execute_trajectory', callback_group=cbg)
        self._hand = ActionClient(node, FollowJointTrajectory, '/hand_controller/follow_joint_trajectory',
                                  callback_group=cbg)
        self._ik = node.create_client(GetPositionIK, '/compute_ik', callback_group=cbg)
        self._fk = node.create_client(GetPositionFK, '/compute_fk', callback_group=cbg)
        self._valid = node.create_client(GetStateValidity, '/check_state_validity', callback_group=cbg)
        self._cart = node.create_client(GetCartesianPath, '/compute_cartesian_path', callback_group=cbg)
        self._scene = node.create_client(ApplyPlanningScene, '/apply_planning_scene', callback_group=cbg)
        self._params = node.create_client(SetParameters, cfg['executor']['node'] + '/set_parameters',
                                          callback_group=cbg)
        self._display = node.create_publisher(DisplayTrajectory, '/display_planned_path', 10)
        # transient local: RViz bắt được dù đăng ký sau khi node đã phát
        self._markers = node.create_publisher(
            MarkerArray, '/rc5_pick/markers', QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self._js = {}
        node.create_subscription(JointState, '/joint_states', self._on_js, 10, callback_group=cbg)
        self._warned_params = False
        self._active = None

    # ------------------------------------------------------------------ tiện ích
    def _on_js(self, msg):
        for n, p in zip(msg.name, msg.position):
            self._js[n] = p

    def _wait(self, fut, timeout):
        t0 = time.monotonic()
        while not fut.done():
            if time.monotonic() - t0 > timeout:
                return None
            time.sleep(0.01)
        return fut.result()

    def _start_state(self, q):
        rs = RobotState()
        rs.is_diff = True
        if q is not None:
            rs.joint_state.name = list(ARM_JOINTS)
            rs.joint_state.position = [float(v) for v in q]
        return rs

    def _send_goal(self, client, goal, timeout):
        fut = client.send_goal_async(goal)
        gh = self._wait(fut, 10.0)
        if gh is None:
            return None, 'không gửi được goal (hết giờ)'
        if not gh.accepted:
            return None, 'goal bị từ chối'
        self._active = gh
        try:
            res = self._wait(gh.get_result_async(), timeout)
        finally:
            self._active = None
        if res is None:
            gh.cancel_goal_async()
            return None, 'hết giờ chờ kết quả (%.0f s), đã huỷ' % timeout
        return res, ''

    def cancel_active(self):
        """Huỷ goal đang chạy (khi Ctrl+C). Trả về True nếu có goal để huỷ."""
        gh = self._active
        if gh is None:
            return False
        self._wait(gh.cancel_goal_async(), 2.0)
        return True

    def wait_ready(self, timeout=30.0, need_hand=True):
        """Chờ move_group (và kẹp nếu need_hand) sẵn sàng. Trả về list tên những thứ còn thiếu."""
        t0 = time.monotonic()
        need = {'move_group /move_action': lambda: self._move.server_is_ready(),
                'move_group /execute_trajectory': lambda: self._exec.server_is_ready(),
                '/compute_ik': lambda: self._ik.service_is_ready(),
                '/compute_cartesian_path': lambda: self._cart.service_is_ready(),
                '/hand_controller': lambda: self._hand.server_is_ready(),
                '/joint_states (tay máy)': lambda: all(n in self._js for n in ARM_JOINTS)}
        if not need_hand:
            del need['/hand_controller']
        while time.monotonic() - t0 < timeout:
            missing = [k for k, f in need.items() if not f()]
            if not missing:
                return []
            time.sleep(0.2)
        return missing

    # ------------------------------------------------------------------ trạng thái
    def current_arm(self):
        if not all(n in self._js for n in ARM_JOINTS):
            return None
        return [self._js[n] for n in ARM_JOINTS]

    def current_gripper(self):
        return self._js.get(GRIPPER_JOINT)

    # ------------------------------------------------------------------ lập kế hoạch
    def compute_ik(self, pos, quat, seed, timeout=0.5, avoid_collisions=True):
        req = GetPositionIK.Request()
        r = req.ik_request
        r.group_name = self.group
        r.robot_state = self._start_state(seed)
        r.avoid_collisions = bool(avoid_collisions)
        r.ik_link_name = self.tip
        r.pose_stamped.header.frame_id = self.frame
        r.pose_stamped.pose = _pose(pos, quat)
        r.timeout = _dur(timeout)
        res = self._wait(self._ik.call_async(req), 5.0)
        if res is None or res.error_code.val != SUCCESS:
            return None
        js = res.solution.joint_state
        names = list(js.name)
        try:
            return [js.position[names.index(n)] for n in ARM_JOINTS]
        except ValueError:
            return None

    def compute_fk(self, q):
        """Cấu hình 6 khớp -> (pos[3], quat[4]) của tcp trong khung cfg['frame']; None nếu lỗi."""
        req = GetPositionFK.Request()
        req.header.frame_id = self.frame
        req.fk_link_names = [self.tip]
        req.robot_state = self._start_state(q)
        res = self._wait(self._fk.call_async(req), 5.0)
        if res is None or res.error_code.val != SUCCESS or not res.pose_stamped:
            return None
        p = res.pose_stamped[0].pose
        return ([p.position.x, p.position.y, p.position.z],
                [p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w])

    def check_state(self, q, g=None):
        """Kiểm tư thế q (6 khớp, rad) có va chạm không. Trả về (True|False, mô tả); (None, lý do) nếu chưa
        có dịch vụ /check_state_validity (không chặn thao tác)."""
        if not self._valid.service_is_ready():
            return None, 'chưa có /check_state_validity'
        req = GetStateValidity.Request()
        req.group_name = self.group
        rs = RobotState()
        rs.is_diff = True
        rs.joint_state.name = list(ARM_JOINTS) + ([GRIPPER_JOINT] if g is not None else [])
        rs.joint_state.position = [float(v) for v in q] + ([float(g)] if g is not None else [])
        req.robot_state = rs
        res = self._wait(self._valid.call_async(req), 2.0)
        if res is None:
            return None, 'hết giờ chờ /check_state_validity'
        if res.valid:
            return True, ''
        pairs = sorted({' – '.join(sorted((c.contact_body_1, c.contact_body_2))) for c in res.contacts})
        return False, ('va chạm: ' + ', '.join(pairs[:3])) if pairs else 'tư thế không hợp lệ'

    def plan_joints(self, goal, start):
        pl = self.cfg['planning']
        req = MotionPlanRequest()
        req.group_name = self.group
        req.num_planning_attempts = int(pl['attempts'])
        req.allowed_planning_time = float(pl['planning_time'])
        req.max_velocity_scaling_factor = float(pl['velocity_scaling'])
        req.max_acceleration_scaling_factor = float(pl['accel_scaling'])
        req.start_state = self._start_state(start)
        ws = req.workspace_parameters
        ws.header.frame_id = self.frame
        ws.min_corner.x = ws.min_corner.y = ws.min_corner.z = -2.0
        ws.max_corner.x = ws.max_corner.y = ws.max_corner.z = 2.0
        tol = math.radians(float(pl['joint_tolerance_deg']))
        c = Constraints()
        for n, v in zip(ARM_JOINTS, goal):
            jc = JointConstraint()
            jc.joint_name = n
            jc.position = float(v)
            jc.tolerance_above = tol
            jc.tolerance_below = tol
            jc.weight = 1.0
            c.joint_constraints.append(jc)
        req.goal_constraints = [c]
        g = MoveGroup.Goal()
        g.request = req
        g.planning_options.plan_only = True
        g.planning_options.planning_scene_diff.is_diff = True
        g.planning_options.planning_scene_diff.robot_state.is_diff = True
        res, err = self._send_goal(self._move, g, float(pl['planning_time']) + 15.0)
        if res is None:
            return None, err
        r = res.result
        if r.error_code.val != SUCCESS:
            return None, err_text(r.error_code.val)
        traj = ensure_timing(r.planned_trajectory)
        return Plan(traj, arm_points(traj)), ''

    def cartesian(self, pos, quat, start):
        cc, pl = self.cfg['cartesian'], self.cfg['planning']
        req = GetCartesianPath.Request()
        req.header.frame_id = self.frame
        req.start_state = self._start_state(start)
        req.group_name = self.group
        req.link_name = self.tip
        req.waypoints = [_pose(pos, quat)]
        req.max_step = float(cc['max_step'])
        req.jump_threshold = 0.0          # tự kiểm bước nhảy khớp trong runner
        req.avoid_collisions = bool(cc['avoid_collisions'])
        if hasattr(req, 'max_velocity_scaling_factor'):
            req.max_velocity_scaling_factor = float(pl['velocity_scaling'])
            req.max_acceleration_scaling_factor = float(pl['accel_scaling'])
        res = self._wait(self._cart.call_async(req), 15.0)
        if res is None:
            return None, 0.0, 'hết giờ chờ /compute_cartesian_path'
        if res.error_code.val != SUCCESS:
            return None, float(res.fraction), err_text(res.error_code.val)
        traj = ensure_timing(res.solution)
        if not traj.joint_trajectory.points:
            return None, float(res.fraction), 'quỹ đạo rỗng'
        return Plan(traj, arm_points(traj)), float(res.fraction), ''

    # ------------------------------------------------------------------ chạy
    def execute(self, plan):
        g = ExecuteTrajectory.Goal()
        g.trajectory = plan.msg
        res, err = self._send_goal(self._exec, g, 300.0)
        if res is None:
            return False, err
        code = res.result.error_code.val
        return code == SUCCESS, ('' if code == SUCCESS else err_text(code))

    def gripper(self, value, timeout=15.0):
        g = FollowJointTrajectory.Goal()
        g.trajectory.joint_names = [GRIPPER_JOINT]
        pt = JointTrajectoryPoint()
        pt.positions = [float(value)]
        pt.time_from_start = _dur(1.0)
        g.trajectory.points = [pt]
        res, err = self._send_goal(self._hand, g, timeout)
        if res is None:
            return False, err
        r = res.result
        if r.error_code != 0:
            return False, '%d %s' % (r.error_code, r.error_string)
        time.sleep(0.2)   # chờ /joint_states cập nhật vị trí kẹp
        return True, ''

    def set_executor_profile(self, prof):
        if not self._params.service_is_ready():
            if not self._warned_params:
                self.node.get_logger().info('Không thấy %s: bỏ qua đổi thông số bám đường (bình thường với demo.launch.py)'
                                            % self._params.srv_name)
                self._warned_params = True
            return False
        req = SetParameters.Request()
        req.parameters = [Parameter(k, value=float(v)).to_parameter_msg() for k, v in prof.items()]
        res = self._wait(self._params.call_async(req), 3.0)
        return res is not None and all(r.successful for r in res.results)

    # ------------------------------------------------------------------ hiển thị
    def _traj_with_gripper(self, plan, g):
        t = RobotTrajectory()
        jt = JointTrajectory()
        jt.header.frame_id = plan.msg.joint_trajectory.header.frame_id
        jt.joint_names = list(ARM_JOINTS) + [GRIPPER_JOINT]
        for src, q in zip(plan.msg.joint_trajectory.points, plan.points):
            pt = JointTrajectoryPoint()
            pt.positions = [float(v) for v in q] + [float(g)]
            pt.time_from_start = src.time_from_start
            jt.points.append(pt)
        t.joint_trajectory = jt
        return t

    def _gripper_traj(self, q, g0, g1, duration=1.0, n=10):
        t = RobotTrajectory()
        t.joint_trajectory.joint_names = list(ARM_JOINTS) + [GRIPPER_JOINT]
        for k in range(n + 1):
            pt = JointTrajectoryPoint()
            pt.positions = [float(v) for v in q] + [float(g0 + (g1 - g0) * k / n)]
            pt.time_from_start = _dur(duration * k / n)
            t.joint_trajectory.points.append(pt)
        return t

    def display(self, plans, timeline=None):
        """Gửi cả chuỗi lên RViz (Trajectory Slider), có cả lúc kẹp đóng/mở."""
        items = timeline or [('arm', p) for p in plans]
        g0 = self.current_gripper()
        if g0 is None:
            g0 = float(self.cfg['gripper']['open'])
        q0 = plans[0].points[0] if plans else self.current_arm()
        g, q, trajs = g0, q0, []
        for kind, x in items:
            if kind == 'arm':
                trajs.append(self._traj_with_gripper(x, g))
                q = x.points[-1]
            else:
                trajs.append(self._gripper_traj(q, g, x))
                g = x
        msg = DisplayTrajectory()
        msg.model_id = 'rc5'
        msg.trajectory = trajs
        rs = RobotState()
        rs.is_diff = True
        rs.joint_state.name = list(ARM_JOINTS) + [GRIPPER_JOINT]
        rs.joint_state.position = [float(v) for v in q0] + [float(g0)]
        msg.trajectory_start = rs
        self._display.publish(msg)

    def wait_marker_subscriber(self, timeout=2.0):
        t0 = time.monotonic()
        while time.monotonic() - t0 < timeout:
            if self._markers.get_subscription_count() > 0:
                return True
            time.sleep(0.05)
        return False

    def publish_markers(self, pick, place, approach):
        """pick/place: dict(pos, yaw). Khối xanh lá = vật, xanh dương = chỗ đặt, mũi tên = hướng hạ xuống."""
        arr = MarkerArray()
        now = self.node.get_clock().now().to_msg()
        for i, (t, rgb, name) in enumerate(((pick, (0.1, 0.8, 0.2), 'pick'), (place, (0.2, 0.4, 1.0), 'place'))):
            q = quat_from_matrix(top_down_rotation(t['yaw']))
            m = Marker()
            m.header.frame_id, m.header.stamp = self.frame, now
            m.ns, m.id, m.type, m.action = name, 0, Marker.CUBE, Marker.ADD
            m.pose = _pose(t['pos'], q)
            m.scale.x, m.scale.y, m.scale.z = 0.03, 0.03, 0.03
            m.color.r, m.color.g, m.color.b, m.color.a = rgb[0], rgb[1], rgb[2], 0.7
            arr.markers.append(m)
            a = Marker()
            a.header.frame_id, a.header.stamp = self.frame, now
            a.ns, a.id, a.type, a.action = name, 1, Marker.ARROW, Marker.ADD
            top = [t['pos'][0], t['pos'][1], t['pos'][2] + approach]
            a.points = [_pose(top, (0, 0, 0, 1)).position, _pose(t['pos'], (0, 0, 0, 1)).position]
            a.pose.orientation.w = 1.0
            a.scale.x, a.scale.y, a.scale.z = 0.008, 0.016, 0.02
            a.color.r, a.color.g, a.color.b, a.color.a = rgb[0], rgb[1], rgb[2], 0.9
            arr.markers.append(a)
            txt = Marker()
            txt.header.frame_id, txt.header.stamp = self.frame, now
            txt.ns, txt.id, txt.type, txt.action = name, 2, Marker.TEXT_VIEW_FACING, Marker.ADD
            txt.pose = _pose([top[0], top[1], top[2] + 0.03], (0, 0, 0, 1))
            txt.scale.z = 0.03
            txt.color.r = txt.color.g = txt.color.b = txt.color.a = 1.0
            txt.text = name
            arr.markers.append(txt)
        self._markers.publish(arr)

    def add_table(self):
        t = self.cfg['table']
        co = CollisionObject()
        co.header.frame_id = self.frame
        co.id = 'rc5_pick_table'
        co.pose.orientation.w = 1.0
        box = SolidPrimitive()
        box.type = SolidPrimitive.BOX
        th = float(t['thickness'])
        box.dimensions = [float(t['size_xy'][0]), float(t['size_xy'][1]), th]
        co.primitives = [box]
        co.primitive_poses = [_pose([t['center_xy'][0], t['center_xy'][1], float(t['z_top']) - th / 2.0],
                                    (0, 0, 0, 1))]
        co.operation = CollisionObject.ADD
        req = ApplyPlanningScene.Request()
        req.scene.is_diff = True
        req.scene.robot_state.is_diff = True
        req.scene.world.collision_objects = [co]
        if not self._scene.wait_for_service(timeout_sec=5.0):
            return False
        res = self._wait(self._scene.call_async(req), 5.0)
        return res is not None and res.success
