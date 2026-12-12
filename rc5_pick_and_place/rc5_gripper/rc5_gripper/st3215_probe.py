#!/usr/bin/env python3
"""Công cụ đo và hiệu chuẩn kẹp ST3215 (không chạy cùng lúc với node kẹp):

    ros2 run rc5_gripper st3215_probe            # chỉ đọc
    ros2 run rc5_gripper st3215_probe --free     # tắt lực giữ, xoay tay, ghi min/max ticks
    ros2 run rc5_gripper st3215_probe --center   # đặt vị trí hiện tại = 2048 (lưu EEPROM)

In vị trí (ticks), góc ước tính, tải, dòng, nhiệt độ, lỗi servo mỗi 0,25 s.

--free: tắt lực giữ để bạn xoay kẹp bằng tay tới mở hết và đóng hết. Khi thoát (Ctrl+C) in ra
        ticks nhỏ nhất/lớn nhất đã thấy và gợi ý ticks_open/ticks_close cho config/st3215.yaml.
        Trước khi bật lực lại, tool đặt đích servo bằng vị trí hiện tại nên kẹp không nhảy.

--center: dùng khi hành trình kẹp vắt qua mốc 0/4095 (ví dụ đọc ra ~3900 khi mở và ~1000 khi đóng).
        Tool tắt lực giữ, bạn xoay kẹp tới khoảng NỬA hành trình rồi nhấn Enter; vị trí đó thành 2048.
        Sau đó chạy --free để đo lại hành trình.
"""
import argparse
import os
import time

from rc5_gripper.gripper_logic import GripperMap, error_text
from rc5_gripper.servo_backend import ServoError, St3215Backend

DEFAULT_PORT = '/dev/serial/by-id/usb-1a86_USB_Single_Serial_5ABA005110-if00'
MARGIN = 20   # lùi vào trong chặn cơ khí khi gợi ý ticks_open/ticks_close


def _config_ticks():
    """Đọc ticks_open/ticks_close từ config/st3215.yaml đã cài, để cột rad khớp với node kẹp."""
    try:
        import yaml
        from ament_index_python.packages import get_package_share_directory
        path = os.path.join(get_package_share_directory('rc5_gripper'), 'config', 'st3215.yaml')
        with open(path) as f:
            p = yaml.safe_load(f)['st3215_gripper']['ros__parameters']
        return int(p['ticks_open']), int(p['ticks_close'])
    except Exception:
        return None


def _line(st, gmap):
    return ('ticks=%4d  ≈%.3f rad  tải=%4d  dòng=%3d  %2d°C  %.1fV  %s'
            % (st.ticks, gmap.ticks_to_rad(st.ticks), st.load, st.current, st.temperature, st.voltage,
               ('LỖI: ' + error_text(st.error)) if st.error else ''))


def _hold_here(be):
    """Đặt đích = vị trí hiện tại rồi bật lực giữ (không để servo nhảy về đích cũ)."""
    st = be.read_state()
    if st is not None:
        be.write_pos(st.ticks, 500, 20)
    be.torque(True)
    return st


def _center(be):
    if not be.torque(False):
        print('Không tắt được lực giữ')
        return 1
    print('Đã tắt lực giữ. Xoay kẹp tới khoảng NỬA hành trình (nửa mở), rồi nhấn Enter. Ctrl+C để huỷ.')
    try:
        input()
    except KeyboardInterrupt:
        st = _hold_here(be)
        print('\nĐã huỷ, không hiệu chuẩn. Bật lực giữ tại ticks=%s' % (st.ticks if st else '?'))
        return 1
    before = be.read_state()
    ok = be.calibrate_middle()
    time.sleep(0.2)
    after = be.read_state()
    _hold_here(be)
    print('Trước: ticks=%s  Sau: ticks=%s  (%s)'
          % (before.ticks if before else '?', after.ticks if after else '?',
             'đã ghi' if ok else 'LỖI ghi, kiểm tra lại'))
    if after is None or abs(after.ticks - 2048) > 30:
        print('Vị trí sau hiệu chuẩn không gần 2048: lệnh hiệu chuẩn không có tác dụng, đừng dùng kết quả.')
        return 1
    print('Xong. Bước tiếp: tắt nguồn HAT rồi bật lại, chạy probe xem ticks vẫn quanh 2048; '
          'sau đó chạy --free để đo hành trình.')
    return 0 if ok else 1


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--port', default=DEFAULT_PORT)
    ap.add_argument('--baudrate', type=int, default=1000000)
    ap.add_argument('--id', type=int, default=1)
    g = ap.add_mutually_exclusive_group()
    g.add_argument('--free', action='store_true', help='tắt lực giữ để xoay bằng tay, ghi min/max ticks')
    g.add_argument('--center', action='store_true', help='đặt vị trí hiện tại thành 2048 (lưu EEPROM)')
    ap.add_argument('--ticks-open', type=int, default=None, help='mặc định: lấy từ config/st3215.yaml')
    ap.add_argument('--ticks-close', type=int, default=None, help='mặc định: lấy từ config/st3215.yaml')
    args = ap.parse_args(argv)

    cfg = _config_ticks() or (1265, 2478)
    gmap = GripperMap(args.ticks_open if args.ticks_open is not None else cfg[0],
                      args.ticks_close if args.ticks_close is not None else cfg[1])
    print('Hành trình dùng để đổi ra rad: mở=%d, đóng=%d ticks' % (gmap.ticks_open, gmap.ticks_close))
    be = St3215Backend(args.port, args.baudrate, args.id)
    try:
        be.open()
    except ServoError as e:
        print('Lỗi: %s' % e)
        return 1
    if args.center:
        try:
            return _center(be)
        finally:
            be.close()

    freed = False
    lo = hi = None
    try:
        if args.free:
            if be.torque(False):
                freed = True
                print('Đã tắt lực giữ. Xoay kẹp tới MỞ HẾT rồi ĐÓNG HẾT. Ctrl+C để thoát.')
            else:
                print('Không tắt được lực giữ')
        while True:
            st = be.read_state()
            if st is None:
                print('(không đọc được servo)')
            else:
                lo = st.ticks if lo is None else min(lo, st.ticks)
                hi = st.ticks if hi is None else max(hi, st.ticks)
                print(_line(st, gmap))
            time.sleep(0.25)
    except KeyboardInterrupt:
        pass
    finally:
        if freed:
            st = _hold_here(be)
            print('\nĐã bật lực giữ lại tại ticks=%s' % (st.ticks if st else '?'))
            if lo is not None:
                print('Ticks nhỏ nhất %d, lớn nhất %d (hành trình %d ticks).' % (lo, hi, hi - lo))
                if lo < 100 or hi > 3995:
                    print('CẢNH BÁO: hành trình chạm sát mốc 0/4095, có thể đã vắt qua mốc. Chạy --center trước.')
                else:
                    print('Gợi ý cho config/st3215.yaml (đã lùi %d ticks khỏi chặn; giả định tăng ticks = đóng, '
                          'thử bằng topic để chắc):' % MARGIN)
                    print('    ticks_open: %d' % (lo + MARGIN))
                    print('    ticks_close: %d' % (hi - MARGIN))
        be.close()
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
