#!/usr/bin/env python3
"""Tạo ảnh AprilTag để in (ra file PNG), kèm viền trắng và dòng ghi id/kích thước.

    ros2 run rc5_vision make_tag --id 0 --size-mm 50                 # ~/rc5_tags/tag36h11_0_50mm.png
    ros2 run rc5_vision make_tag --id 0 1 2 --size-mm 50 --dpi 300

In ở tỉ lệ 100% (không "fit to page"), rồi ĐO LẠI cạnh ô vuông đen ngoài cùng bằng thước và ghi số đo
thật vào tag_size trong config/vision.yaml. Kích thước tag là cạnh ô vuông đen, không tính viền trắng.
"""
import argparse
import os

import cv2
import numpy as np

from rc5_vision.tag_core import FAMILIES, has_aruco


def render(tag_id, size_mm, dpi=300, family='36h11'):
    ar = cv2.aruco
    dict_id = getattr(ar, FAMILIES[family])
    d = ar.getPredefinedDictionary(dict_id) if hasattr(ar, 'getPredefinedDictionary') else ar.Dictionary_get(dict_id)
    px = int(round(size_mm / 25.4 * dpi))
    if hasattr(ar, 'generateImageMarker'):
        m = ar.generateImageMarker(d, tag_id, px)
    else:
        m = ar.drawMarker(d, tag_id, px)
    margin = max(px // 4, 20)
    text_h = max(dpi // 6, 30)
    page = np.full((px + 2 * margin + text_h, px + 2 * margin), 255, np.uint8)
    page[margin:margin + px, margin:margin + px] = m
    cv2.putText(page, 'tag%s id %d  %.0f mm (do lai sau khi in)' % (family, tag_id, size_mm),
                (margin, px + 2 * margin + text_h // 2), cv2.FONT_HERSHEY_SIMPLEX, max(dpi / 600.0, 0.4), 0, 1)
    return page


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--id', type=int, nargs='+', default=[0])
    ap.add_argument('--size-mm', type=float, default=50.0)
    ap.add_argument('--dpi', type=int, default=300)
    ap.add_argument('--family', default='36h11', choices=sorted(FAMILIES))
    ap.add_argument('--out', default='~/rc5_tags')
    args = ap.parse_args(argv)
    if not has_aruco():
        print('OpenCV không có module aruco (xem README mục M4).')
        return 1
    out = os.path.expanduser(args.out)
    os.makedirs(out, exist_ok=True)
    for i in args.id:
        path = os.path.join(out, 'tag%s_%d_%gmm.png' % (args.family, i, args.size_mm))
        page = render(i, args.size_mm, args.dpi, args.family)
        try:  # ghi DPI vào PNG để máy in in đúng kích thước khi chọn tỉ lệ 100%
            from PIL import Image
            Image.fromarray(page).save(path, dpi=(args.dpi, args.dpi))
        except ImportError:
            cv2.imwrite(path, page)
        print('Đã tạo %s (in ở %d dpi, tỉ lệ 100%%)' % (path, args.dpi))
    print('Mở được từ Windows: \\\\wsl$\\Ubuntu-D' + out.replace('/', '\\'))
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
