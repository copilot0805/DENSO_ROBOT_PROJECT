import math
import os

import cv2
import numpy as np
import pytest

from rc5_vision.calib_io import empty_calib, fill_image, image_to_array, is_calibrated, load_calib, save_calib
from rc5_vision.tag_core import detect_tags, make_detector, rvec_to_quat

K = np.array([[600.0, 0, 320], [0, 600.0, 240], [0, 0, 1]])


class Img:
    pass


def scene(tag_id, size, rvec, tvec, D=np.zeros(5)):
    ar = cv2.aruco
    d = ar.getPredefinedDictionary(ar.DICT_APRILTAG_36h11) if hasattr(ar, 'getPredefinedDictionary') \
        else ar.Dictionary_get(ar.DICT_APRILTAG_36h11)
    S, M = 400, 100
    m = ar.generateImageMarker(d, tag_id, S) if hasattr(ar, 'generateImageMarker') else ar.drawMarker(d, tag_id, S)
    tex = np.full((S + 2 * M, S + 2 * M), 255, np.uint8)
    tex[M:M + S, M:M + S] = m
    ext = size * (S + 2 * M) / S / 2
    obj = np.array([[-ext, ext, 0], [ext, ext, 0], [ext, -ext, 0], [-ext, -ext, 0]])
    pts, _ = cv2.projectPoints(obj, rvec, tvec, K, D)
    src = np.float32([[0, 0], [S + 2 * M, 0], [S + 2 * M, S + 2 * M], [0, S + 2 * M]])
    H = cv2.getPerspectiveTransform(src, np.float32(pts.reshape(4, 2)))
    return cv2.warpPerspective(tex, H, (640, 480), borderValue=170)


def test_calib_roundtrip(tmp_path):
    c = empty_calib(640, 480)
    assert not is_calibrated(c)
    c['K'] = [600.0, 0, 320, 0, 601.0, 240, 0, 0, 1]
    c['D'] = [0.1, -0.2, 0.0, 0.0, 0.05]
    p = str(tmp_path / 'a' / 'cam.yaml')
    save_calib(c, p)
    back = load_calib(p)
    assert back == c and is_calibrated(back)
    assert load_calib(str(tmp_path / 'none.yaml')) is None


@pytest.mark.parametrize('enc', ['bgr8', 'rgb8', 'mono8'])
def test_image_roundtrip(enc):
    img = np.random.RandomState(0).randint(0, 255, (48, 64, 3 if enc != 'mono8' else 1), np.uint8)
    if enc == 'mono8':
        img = img[:, :, 0]
    msg = fill_image(Img(), img[:, :, ::-1] if enc == 'rgb8' else img, enc)
    back, e = image_to_array(msg)
    assert e == enc and np.array_equal(back, img)


@pytest.mark.parametrize('rx, ry, rz, t', [
    (0.0, 0.0, 0.0, (0.0, 0.0, 0.4)),
    (0.3, -0.2, 0.2, (0.05, -0.03, 0.35)),
    (-0.5, 0.2, 0.4, (-0.08, 0.06, 0.5)),
])
def test_tag_pose_accuracy(rx, ry, rz, t):
    rvec, tvec = np.array([math.pi + rx, ry, rz]), np.array(t)
    dets = detect_tags(scene(3, 0.05, rvec, tvec), make_detector('36h11'), K, np.zeros(5), 0.05)
    assert len(dets) == 1 and dets[0].id == 3
    d = dets[0]
    assert np.linalg.norm(d.tvec - tvec) < 0.003
    R1, _ = cv2.Rodrigues(rvec)
    R2, _ = cv2.Rodrigues(d.rvec)
    assert math.degrees(math.acos(min(1.0, (np.trace(R1.T @ R2) - 1) / 2))) < 1.5
    q = rvec_to_quat(d.rvec)
    assert abs(sum(v * v for v in q) - 1.0) < 1e-9 and q[3] >= 0


def test_uncalibrated_gives_ids_only_and_sizes_override():
    det = make_detector('36h11')
    d = detect_tags(scene(7, 0.05, np.array([math.pi, 0, 0]), np.array([0, 0, 0.4])), det, None, None, 0.05)
    assert d[0].id == 7 and d[0].tvec is None
    # cùng ảnh nhưng khai báo tag 7 cỡ 0.10 m -> khoảng cách tính ra gấp đôi
    d2 = detect_tags(scene(7, 0.05, np.array([math.pi, 0, 0]), np.array([0, 0, 0.4])), det, K, np.zeros(5), 0.05, {7: 0.10})
    assert d2[0].tvec[2] == pytest.approx(0.8, abs=0.01)
