"""Chương trình dạy tay (M3): đọc/ghi YAML và đổi sang các bước của rc5_pick.Runner. Không phụ thuộc ROS.

Định dạng file (mặc định ở ~/rc5_programs/<tên>.yaml):

    format: 1
    name: demo
    created: '2026-12-12T20:30:00'
    frame: base_link
    steps:
      - {type: joints, deg: [j1, j2, j3, j4, j5, j6]}                 # đi tự do (OMPL) tới cấu hình khớp
      - {type: line, pos: [x, y, z], quat: [qx, qy, qz, qw],
         deg: [j1, ..., j6]}                                          # đi thẳng tới tư thế tcp, giữ hướng kẹp
      - {type: gripper, value: close}                                 # open | close | số rad
      - {type: wait, sec: 1.0}

`deg` của bước `line` chỉ để tham khảo (cấu hình khớp lúc dạy). Có thể sửa tay file này.
"""
import datetime
import math
import os

import yaml

from rc5_pick.sequence import Step

FORMAT = 1
TYPES = ('joints', 'line', 'gripper', 'wait')


def default_dir():
    return os.path.expanduser('~/rc5_programs')


def resolve(name_or_path):
    """'demo' -> ~/rc5_programs/demo.yaml; đường dẫn (có / hoặc .yaml) giữ nguyên."""
    if os.sep in name_or_path or name_or_path.endswith(('.yaml', '.yml')):
        return os.path.expanduser(name_or_path)
    return os.path.join(default_dir(), name_or_path + '.yaml')


def new_program(name, frame='base_link'):
    return {'format': FORMAT, 'name': name,
            'created': datetime.datetime.now().replace(microsecond=0).isoformat(),
            'frame': frame, 'steps': []}


def _deg(rad6):
    return [round(math.degrees(v), 3) for v in rad6]


def make_joints(rad6):
    return {'type': 'joints', 'deg': _deg(rad6)}


def make_line(pos, quat, rad6):
    return {'type': 'line', 'pos': [round(float(v), 5) for v in pos],
            'quat': [round(float(v), 6) for v in quat], 'deg': _deg(rad6)}


def make_gripper(value):
    if value not in ('open', 'close'):
        value = float(value)
    return {'type': 'gripper', 'value': value}


def make_wait(sec):
    sec = float(sec)
    if sec <= 0.0:
        raise ValueError('thời gian chờ phải > 0')
    return {'type': 'wait', 'sec': sec}


def insert(prog, step, index=None):
    """Chèn bước vào vị trí index (None: cuối chương trình). Trả về vị trí của bước vừa chèn."""
    steps = prog['steps']
    if index is None or index >= len(steps):
        steps.append(step)
        return len(steps) - 1
    index = max(0, int(index))
    steps.insert(index, step)
    return index


def remove(prog, index):
    return prog['steps'].pop(index)


def move(prog, index, delta):
    """Dời bước index lên (delta < 0) hoặc xuống. Trả về vị trí mới."""
    steps = prog['steps']
    j = max(0, min(len(steps) - 1, index + delta))
    steps.insert(j, steps.pop(index))
    return j


def add_joints(prog, rad6):
    insert(prog, make_joints(rad6))


def add_line(prog, pos, quat, rad6):
    insert(prog, make_line(pos, quat, rad6))


def add_gripper(prog, value):
    insert(prog, make_gripper(value))


def add_wait(prog, sec):
    insert(prog, make_wait(sec))


def save(prog, path):
    d = os.path.dirname(path)
    if d:
        os.makedirs(d, exist_ok=True)
    tmp = path + '.tmp'
    with open(tmp, 'w') as f:
        f.write('# Chương trình dạy tay RC5 (rc5_teach). Sửa tay được; xem rc5_teach/program.py.\n')
        yaml.safe_dump(prog, f, sort_keys=False, allow_unicode=True, default_flow_style=None)
    os.replace(tmp, path)   # ghi trọn rồi mới thay, không để file dở dang


def validate(prog):
    """Ném ValueError (kèm số bước) nếu file sai định dạng."""
    if not isinstance(prog, dict) or not isinstance(prog.get('steps'), list):
        raise ValueError('file không có danh sách steps')
    if prog.get('format', FORMAT) != FORMAT:
        raise ValueError('format %s không hỗ trợ (cần %d)' % (prog.get('format'), FORMAT))
    for i, s in enumerate(prog['steps'], 1):
        t = s.get('type') if isinstance(s, dict) else None
        if t not in TYPES:
            raise ValueError('bước %d: type phải là một trong %s' % (i, ', '.join(TYPES)))
        if t in ('joints', 'line') and (not isinstance(s.get('deg'), list) or len(s['deg']) != 6):
            raise ValueError('bước %d: deg phải có 6 góc' % i)
        if t == 'line':
            if len(s.get('pos') or []) != 3 or len(s.get('quat') or []) != 4:
                raise ValueError('bước %d: line cần pos (3 số) và quat (4 số)' % i)
            n = math.sqrt(sum(float(v) ** 2 for v in s['quat']))
            if abs(n - 1.0) > 0.01:
                raise ValueError('bước %d: quat không chuẩn hoá (độ dài %.3f)' % (i, n))
        if t == 'gripper' and s.get('value') not in ('open', 'close') and not isinstance(s.get('value'), (int, float)):
            raise ValueError('bước %d: gripper value phải là open, close hoặc số rad' % i)
        if t == 'wait' and not (isinstance(s.get('sec'), (int, float)) and s['sec'] > 0):
            raise ValueError('bước %d: wait cần sec > 0' % i)
    return prog


def load(path):
    with open(path) as f:
        return validate(yaml.safe_load(f))


def describe(s):
    t = s['type']
    if t == 'joints':
        return 'đi tự do tới khớp [%s]' % ', '.join('%.1f' % v for v in s['deg'])
    if t == 'line':
        return 'đi thẳng tới tcp (%.3f, %.3f, %.3f)' % tuple(s['pos'])
    if t == 'gripper':
        v = s['value']
        return 'mở kẹp' if v == 'open' else 'đóng kẹp' if v == 'close' else 'kẹp tới %.3f rad' % float(v)
    return 'chờ %.1f s' % s['sec']


def to_steps(prog, cfg):
    """Chương trình -> list rc5_pick.sequence.Step cho Runner. cfg: cấu hình rc5_pick (khoá 'gripper')."""
    g = cfg['gripper']
    out = []
    for i, s in enumerate(prog['steps'], 1):
        title = 'Bước %d: %s' % (i, describe(s))
        t = s['type']
        if t == 'joints':
            out.append(Step('joints', title, None, [math.radians(v) for v in s['deg']]))
        elif t == 'line':
            out.append(Step('cartesian', title, None, {'pos': [float(v) for v in s['pos']],
                                                       'quat': [float(v) for v in s['quat']]}))
        elif t == 'gripper':
            v = s['value']
            rad = float(g['open']) if v == 'open' else float(g['close']) if v == 'close' else float(v)
            out.append(Step('gripper', title, None, rad))
        else:
            out.append(Step('wait', title, None, float(s['sec'])))
    return out
