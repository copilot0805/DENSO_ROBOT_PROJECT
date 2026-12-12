"""Dựng danh sách bước của chuỗi gắp đặt từ file cấu hình (thuần Python, không ROS).

Mỗi bước là một Step:
  kind    'gripper' | 'joints' | 'pose' | 'cartesian'
  title   mô tả ngắn để in ra và hỏi xác nhận
  group   'pick' | 'place' | None  (bước cùng nhóm dùng chung góc yaw đã chọn ở bước 'pose')
  data    gripper:   giá trị rad của gripper_gear_right_joint
          joints:    list 6 góc khớp (rad)
          pose/cartesian: dict(pos=[x, y, z], yaw=rad)
"""
import math
from collections import namedtuple

from rc5_pick.geometry import back_off, top_down_rotation

Step = namedtuple('Step', 'kind title group data')

DEFAULTS = {
    'frame': 'base_link',
    'ready_joints_deg': [0.0, 0.0, 90.0, 0.0, 90.0, 0.0],
    'pick': {'x': 0.0, 'y': 0.55, 'z': 0.05, 'yaw_deg': 0.0},
    'place': {'x': 0.25, 'y': 0.45, 'z': 0.05, 'yaw_deg': 0.0},
    'approach_dist': 0.12,
    'lift_dist': 0.12,
    'gripper': {'open': 1.48353, 'close': 0.087266, 'empty_tol': 0.05},
    'planning': {'group': 'arm', 'tip': 'tcp', 'planning_time': 5.0, 'attempts': 5,
                 'velocity_scaling': 0.2, 'accel_scaling': 0.2, 'joint_tolerance_deg': 0.5},
    'cartesian': {'max_step': 0.005, 'min_fraction': 0.99, 'max_joint_jump_deg': 8.0,
                  'avoid_collisions': True},
    'safety': {'wrist_singular_deg': 5.0, 'wrist_warn_deg': 12.0, 'margin_deg': 5.0,
               'lim_lo_deg': [-170.0, -100.0, -119.0, -190.0, -120.0, -360.0],
               'lim_hi_deg': [170.0, 135.0, 169.0, 190.0, 120.0, 360.0]},
    'executor': {'node': '/rc5_trajectory_executor',
                 'free': {'max_lead_deg': 3.5, 'min_step_deg': 1.0},
                 'cartesian': {'max_lead_deg': 1.5, 'min_step_deg': 0.5}},
    'table': {'enabled': False, 'z_top': 0.0, 'center_xy': [0.0, 0.5], 'size_xy': [1.2, 0.8],
              'thickness': 0.04},
}


def merge(base, over):
    """Gộp đệ quy cấu hình người dùng lên mặc định (khoá lạ vẫn giữ lại)."""
    out = dict(base)
    for k, v in (over or {}).items():
        if isinstance(v, dict) and isinstance(out.get(k), dict):
            out[k] = merge(out[k], v)
        else:
            out[k] = v
    return out


def target(spec):
    """{'x','y','z','yaw_deg'} -> dict(pos, yaw)."""
    for k in ('x', 'y', 'z'):
        if k not in spec:
            raise ValueError('thiếu %s trong %s' % (k, spec))
    return {'pos': [float(spec['x']), float(spec['y']), float(spec['z'])],
            'yaw': math.radians(float(spec.get('yaw_deg', 0.0)))}


def _offset(t, dist):
    R = top_down_rotation(t['yaw'])
    return {'pos': back_off(t['pos'], R, dist), 'yaw': t['yaw']}


def build_steps(cfg, only='all', swap=False):
    """Danh sách Step cho một chu kỳ. only: 'all' | 'pick' | 'place'. swap: đổi chỗ pick và place."""
    pick, place = target(cfg['pick']), target(cfg['place'])
    if swap:
        pick, place = place, pick
    ready = [math.radians(v) for v in cfg['ready_joints_deg']]
    g = cfg['gripper']
    a, lift = float(cfg['approach_dist']), float(cfg['lift_dist'])

    pick_steps = [
        Step('gripper', 'Mở kẹp', None, float(g['open'])),
        Step('joints', 'Về tư thế chờ (ready)', None, ready),
        Step('pose', 'Đi tự do tới trên vật (cách %.0f mm)' % (a * 1000), 'pick', _offset(pick, a)),
        Step('cartesian', 'Hạ thẳng xuống vật, giữ hướng kẹp', 'pick', pick),
        Step('gripper', 'Đóng kẹp', None, float(g['close'])),
        Step('cartesian', 'Nhấc thẳng lên %.0f mm' % (lift * 1000), 'pick', _offset(pick, lift)),
    ]
    place_steps = [
        Step('pose', 'Đi tự do tới trên chỗ đặt (cách %.0f mm)' % (a * 1000), 'place', _offset(place, a)),
        Step('cartesian', 'Hạ thẳng xuống chỗ đặt, giữ hướng kẹp', 'place', place),
        Step('gripper', 'Mở kẹp (thả vật)', None, float(g['open'])),
        Step('cartesian', 'Rút thẳng lên %.0f mm' % (a * 1000), 'place', _offset(place, a)),
        Step('joints', 'Về tư thế chờ (ready)', None, ready),
    ]
    if only == 'pick':
        return pick_steps
    if only == 'place':
        return place_steps
    if only != 'all':
        raise ValueError("only phải là 'all', 'pick' hoặc 'place'")
    return pick_steps + place_steps
