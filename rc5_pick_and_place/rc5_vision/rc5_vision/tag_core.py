"""Nhận AprilTag bằng OpenCV ArUco và tính tư thế tag trong khung quang học của camera (không phụ thuộc ROS).

Chạy được với cả API cũ (OpenCV 4.6 của Ubuntu 24.04: aruco.detectMarkers, Dictionary_get,
DetectorParameters_create) lẫn API mới (4.7+: aruco.ArucoDetector).

Khung tag: gốc ở tâm tag, x sang phải, y lên trên (nhìn chính diện tag), z vuông góc mặt tag hướng ra
phía camera. Khung quang học camera: x sang phải ảnh, y xuống dưới ảnh, z nhìn ra phía trước.
"""
import math
from collections import namedtuple

import cv2
import numpy as np

Detection = namedtuple('Detection', 'id corners size rvec tvec reproj_px')

FAMILIES = {'36h11': 'DICT_APRILTAG_36h11', '25h9': 'DICT_APRILTAG_25h9',
            '16h5': 'DICT_APRILTAG_16h5', '36h10': 'DICT_APRILTAG_36h10'}


def has_aruco():
    return hasattr(cv2, 'aruco')


def make_detector(family='36h11'):
    """Trả về hàm gray -> (corners, ids). Ném RuntimeError nếu OpenCV không có module aruco."""
    if not has_aruco():
        raise RuntimeError('OpenCV (%s) không có module aruco: cài gói opencv có contrib' % cv2.__version__)
    ar = cv2.aruco
    if family not in FAMILIES:
        raise ValueError('họ tag %s không hỗ trợ (chọn: %s)' % (family, ', '.join(FAMILIES)))
    dict_id = getattr(ar, FAMILIES[family])
    dictionary = ar.getPredefinedDictionary(dict_id) if hasattr(ar, 'getPredefinedDictionary') \
        else ar.Dictionary_get(dict_id)
    if hasattr(ar, 'DetectorParameters_create'):     # OpenCV <= 4.6: DetectorParameters() chưa khởi tạo, gây crash
        params = ar.DetectorParameters_create()
    else:
        params = ar.DetectorParameters()
    if hasattr(ar, 'CORNER_REFINE_APRILTAG'):
        params.cornerRefinementMethod = ar.CORNER_REFINE_APRILTAG
    if hasattr(ar, 'ArucoDetector'):
        det = ar.ArucoDetector(dictionary, params)

        def detect(gray):
            corners, ids, _ = det.detectMarkers(gray)
            return corners, ids
    else:
        def detect(gray):
            corners, ids, _ = ar.detectMarkers(gray, dictionary, parameters=params)
            return corners, ids
    return detect


def tag_object_points(size):
    """4 góc theo thứ tự ArUco (trên-trái, trên-phải, dưới-phải, dưới-trái) trong khung tag; cần cho IPPE_SQUARE."""
    h = size / 2.0
    return np.array([[-h, h, 0.0], [h, h, 0.0], [h, -h, 0.0], [-h, -h, 0.0]], dtype=np.float64)


def estimate(corners, size, K, D):
    """Góc ảnh (4x2) -> (rvec, tvec, sai số chiếu lại px), khung camera_from_tag. Chọn nghiệm IPPE sai số nhỏ hơn."""
    obj = tag_object_points(size)
    img = np.asarray(corners, dtype=np.float64).reshape(4, 2)
    K = np.asarray(K, dtype=np.float64).reshape(3, 3)
    D = np.asarray(D, dtype=np.float64).reshape(-1)
    n, rvecs, tvecs, errs = cv2.solvePnPGeneric(obj, img, K, D, flags=cv2.SOLVEPNP_IPPE_SQUARE)
    best = None
    for i in range(int(n)):
        proj, _ = cv2.projectPoints(obj, rvecs[i], tvecs[i], K, D)
        e = float(np.sqrt(np.mean(np.sum((proj.reshape(4, 2) - img) ** 2, axis=1))))
        if float(np.asarray(tvecs[i]).reshape(-1)[2]) > 0 and (best is None or e < best[2]):
            best = (rvecs[i].reshape(3), tvecs[i].reshape(3), e)
    return best


def detect_tags(gray, detect, K, D, default_size, sizes=None):
    """Ảnh xám -> list Detection. K None/0 (chưa hiệu chuẩn) thì vẫn trả id + góc, rvec/tvec = None."""
    corners, ids = detect(gray)
    out = []
    if ids is None:
        return out
    calibrated = K is not None and float(np.asarray(K).reshape(-1)[0]) > 0.0
    for c, i in zip(corners, np.asarray(ids).reshape(-1)):
        i = int(i)
        size = float((sizes or {}).get(i, default_size))
        c = np.asarray(c, dtype=np.float64).reshape(4, 2)
        if calibrated:
            est = estimate(c, size, K, D)
            if est is not None:
                out.append(Detection(i, c, size, est[0], est[1], est[2]))
                continue
        out.append(Detection(i, c, size, None, None, None))
    return out


def rvec_to_quat(rvec):
    """Vector Rodrigues -> quaternion (x, y, z, w)."""
    R, _ = cv2.Rodrigues(np.asarray(rvec, dtype=np.float64).reshape(3))
    tr = R[0, 0] + R[1, 1] + R[2, 2]
    if tr > 0:
        s = math.sqrt(tr + 1.0) * 2
        q = [(R[2, 1] - R[1, 2]) / s, (R[0, 2] - R[2, 0]) / s, (R[1, 0] - R[0, 1]) / s, 0.25 * s]
    elif R[0, 0] > R[1, 1] and R[0, 0] > R[2, 2]:
        s = math.sqrt(1.0 + R[0, 0] - R[1, 1] - R[2, 2]) * 2
        q = [0.25 * s, (R[0, 1] + R[1, 0]) / s, (R[0, 2] + R[2, 0]) / s, (R[2, 1] - R[1, 2]) / s]
    elif R[1, 1] > R[2, 2]:
        s = math.sqrt(1.0 + R[1, 1] - R[0, 0] - R[2, 2]) * 2
        q = [(R[0, 1] + R[1, 0]) / s, 0.25 * s, (R[1, 2] + R[2, 1]) / s, (R[0, 2] - R[2, 0]) / s]
    else:
        s = math.sqrt(1.0 + R[2, 2] - R[0, 0] - R[1, 1]) * 2
        q = [(R[0, 2] + R[2, 0]) / s, (R[1, 2] + R[2, 1]) / s, 0.25 * s, (R[1, 0] - R[0, 1]) / s]
    n = math.sqrt(sum(v * v for v in q))
    q = [v / n for v in q]
    return tuple(-v for v in q) if q[3] < 0 else tuple(q)


def draw(img, dets, K, D, axis_len_ratio=0.5):
    """Vẽ khung tag, id, trục toạ độ và khoảng cách lên ảnh BGR (sửa tại chỗ)."""
    for d in dets:
        pts = d.corners.astype(int).reshape(-1, 1, 2)
        cv2.polylines(img, [pts], True, (0, 255, 0), 2)
        c = d.corners.mean(axis=0).astype(int)
        label = 'id %d' % d.id
        if d.tvec is not None:
            cv2.drawFrameAxes(img, np.asarray(K, np.float64).reshape(3, 3), np.asarray(D, np.float64),
                              d.rvec, d.tvec, d.size * axis_len_ratio)
            label += '  %.0f mm' % (np.linalg.norm(d.tvec) * 1000)
        cv2.putText(img, label, (int(c[0]) + 8, int(c[1]) - 8), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 255), 2)
    return img
