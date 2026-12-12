"""Đọc/ghi file hiệu chuẩn camera theo định dạng YAML chuẩn của ROS (camera_calibration_parsers),
và chuyển ảnh numpy <-> sensor_msgs/Image không cần cv_bridge. Phần đọc/ghi không phụ thuộc ROS.
"""
import os

import numpy as np
import yaml


def empty_calib(width, height, name='rc5_cam'):
    """Hiệu chuẩn rỗng: K toàn 0 nghĩa là CHƯA hiệu chuẩn (theo quy ước CameraInfo)."""
    return {'image_width': int(width), 'image_height': int(height), 'camera_name': name,
            'distortion_model': 'plumb_bob', 'K': [0.0] * 9, 'D': [0.0] * 5,
            'R': [1.0, 0, 0, 0, 1.0, 0, 0, 0, 1.0], 'P': [0.0] * 12}


def is_calibrated(calib):
    return calib is not None and calib['K'][0] > 0.0 and calib['K'][4] > 0.0


def load_calib(path):
    """File YAML ROS -> dict(image_width, image_height, camera_name, distortion_model, K, D, R, P). None nếu chưa có."""
    path = os.path.expanduser(path)
    if not os.path.exists(path):
        return None
    with open(path) as f:
        y = yaml.safe_load(f)
    return {'image_width': int(y['image_width']), 'image_height': int(y['image_height']),
            'camera_name': y.get('camera_name', 'camera'),
            'distortion_model': y.get('distortion_model', 'plumb_bob'),
            'K': [float(v) for v in y['camera_matrix']['data']],
            'D': [float(v) for v in y['distortion_coefficients']['data']],
            'R': [float(v) for v in y['rectification_matrix']['data']],
            'P': [float(v) for v in y['projection_matrix']['data']]}


def save_calib(calib, path):
    path = os.path.expanduser(path)
    d = os.path.dirname(path)
    if d:
        os.makedirs(d, exist_ok=True)
    y = {'image_width': calib['image_width'], 'image_height': calib['image_height'],
         'camera_name': calib['camera_name'],
         'camera_matrix': {'rows': 3, 'cols': 3, 'data': list(calib['K'])},
         'distortion_model': calib['distortion_model'],
         'distortion_coefficients': {'rows': 1, 'cols': len(calib['D']), 'data': list(calib['D'])},
         'rectification_matrix': {'rows': 3, 'cols': 3, 'data': list(calib['R'])},
         'projection_matrix': {'rows': 3, 'cols': 4, 'data': list(calib['P'])}}
    tmp = path + '.tmp'
    with open(tmp, 'w') as f:
        yaml.safe_dump(y, f, sort_keys=False, default_flow_style=None)
    os.replace(tmp, path)


def calib_from_msg(msg):
    return {'image_width': int(msg.width), 'image_height': int(msg.height), 'camera_name': 'rc5_cam',
            'distortion_model': msg.distortion_model or 'plumb_bob',
            'K': [float(v) for v in msg.k], 'D': [float(v) for v in msg.d],
            'R': [float(v) for v in msg.r], 'P': [float(v) for v in msg.p]}


def fill_msg(msg, calib):
    msg.width, msg.height = calib['image_width'], calib['image_height']
    msg.distortion_model = calib['distortion_model']
    msg.k, msg.d, msg.r, msg.p = list(calib['K']), list(calib['D']), list(calib['R']), list(calib['P'])
    return msg


def image_to_array(msg):
    """sensor_msgs/Image -> (ảnh BGR hoặc xám dạng numpy, encoding). Hỗ trợ bgr8, rgb8, mono8."""
    enc = msg.encoding.lower()
    ch = {'bgr8': 3, 'rgb8': 3, 'mono8': 1}.get(enc)
    if ch is None:
        raise ValueError('encoding %s chưa hỗ trợ (cần bgr8, rgb8, mono8)' % msg.encoding)
    buf = np.frombuffer(bytes(msg.data), dtype=np.uint8)
    rows = buf.reshape(msg.height, msg.step)[:, :msg.width * ch]
    img = rows.reshape(msg.height, msg.width, ch) if ch == 3 else rows.reshape(msg.height, msg.width)
    if enc == 'rgb8':
        img = img[:, :, ::-1]
    return np.ascontiguousarray(img), enc


def fill_image(msg, img, encoding='bgr8'):
    msg.height, msg.width = int(img.shape[0]), int(img.shape[1])
    msg.encoding = encoding
    msg.is_bigendian = 0
    msg.step = int(img.shape[1] * (img.shape[2] if img.ndim == 3 else 1))
    msg.data = np.ascontiguousarray(img).tobytes()
    return msg
