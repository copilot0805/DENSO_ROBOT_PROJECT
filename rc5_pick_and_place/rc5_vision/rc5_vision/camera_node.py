#!/usr/bin/env python3
"""Node camera USB bằng OpenCV (MJPG), thay cho usb_cam (usb_cam bị crash với MJPEG và đứng hình với YUYV
khi camera nối qua usbipd vào WSL).

Phát (trong namespace /camera):
  image_raw            sensor_msgs/Image (bgr8)
  image_raw/compressed sensor_msgs/CompressedImage (jpeg, chỉ mã hoá khi có người nhận; để xem qua mạng)
  camera_info          sensor_msgs/CameraInfo (từ file hiệu chuẩn; K = 0 nếu chưa hiệu chuẩn)
Dịch vụ:
  set_camera_info      nút COMMIT của camera_calibration gọi vào đây; lưu ra calib_file

Tham số: device (/dev/video0 hoặc số), width, height, fps, fourcc, frame_id, camera_name, calib_file, jpeg_quality.
"""
import os
import threading
import time

import cv2
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import CameraInfo, CompressedImage, Image
from sensor_msgs.srv import SetCameraInfo

from rc5_vision.calib_io import calib_from_msg, empty_calib, fill_image, fill_msg, is_calibrated, load_calib, save_calib


class CameraNode(Node):
    def __init__(self):
        super().__init__('camera')
        p = self.declare_parameter
        self.device = str(p('device', '/dev/video0').value)
        self.width = int(p('width', 640).value)
        self.height = int(p('height', 480).value)
        self.fps = float(p('fps', 15.0).value)
        self.fourcc = str(p('fourcc', 'MJPG').value)
        self.frame_id = str(p('frame_id', 'camera_optical_frame').value)
        self.camera_name = str(p('camera_name', 'rc5_cam').value)
        self.calib_file = os.path.expanduser(str(p('calib_file', '~/.ros/camera_info/rc5_cam.yaml').value))
        self.jpeg_quality = int(p('jpeg_quality', 80).value)

        self.calib = load_calib(self.calib_file)
        if self.calib is None:
            self.get_logger().warning('Chưa có file hiệu chuẩn %s: camera_info có K = 0 (chưa hiệu chuẩn). '
                                      'Hiệu chuẩn bằng camera_calibration rồi bấm COMMIT (xem README mục M4).'
                                      % self.calib_file)
            self.calib = empty_calib(self.width, self.height, self.camera_name)
        elif (self.calib['image_width'], self.calib['image_height']) != (self.width, self.height):
            self.get_logger().warning('File hiệu chuẩn cho ảnh %dx%d nhưng camera đang %dx%d: hiệu chuẩn lại'
                                      % (self.calib['image_width'], self.calib['image_height'], self.width, self.height))
        else:
            self.get_logger().info('Đã nạp hiệu chuẩn %s (fx=%.1f fy=%.1f)'
                                   % (self.calib_file, self.calib['K'][0], self.calib['K'][4]))

        self.pub_img = self.create_publisher(Image, 'image_raw', 5)
        self.pub_jpg = self.create_publisher(CompressedImage, 'image_raw/compressed', 5)
        self.pub_info = self.create_publisher(CameraInfo, 'camera_info', 5)
        self.create_service(SetCameraInfo, 'set_camera_info', self._on_set_info)
        self._stop = threading.Event()
        self._n = 0
        self._t_stat = time.monotonic()
        self._th = threading.Thread(target=self._loop, daemon=True)
        self._th.start()

    # ------------------------------------------------------------------ hiệu chuẩn
    def _on_set_info(self, req, resp):
        calib = calib_from_msg(req.camera_info)
        calib['camera_name'] = self.camera_name
        try:
            save_calib(calib, self.calib_file)
        except OSError as e:
            resp.success, resp.status_message = False, 'không ghi được %s: %s' % (self.calib_file, e)
            return resp
        self.calib = calib
        self.get_logger().info('Đã lưu hiệu chuẩn vào %s (fx=%.1f fy=%.1f)' % (self.calib_file, calib['K'][0], calib['K'][4]))
        resp.success, resp.status_message = True, 'đã lưu ' + self.calib_file
        return resp

    # ------------------------------------------------------------------ chụp
    def _open(self):
        dev = int(self.device) if self.device.isdigit() else self.device
        cap = cv2.VideoCapture(dev, cv2.CAP_V4L2)
        if not cap.isOpened():
            return None
        cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*self.fourcc[:4].ljust(4)))
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, self.width)
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, self.height)
        cap.set(cv2.CAP_PROP_FPS, self.fps)
        cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
        w, h = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH)), int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
        self.get_logger().info('Mở %s: %dx%d, %.0f fps yêu cầu, định dạng %s' % (self.device, w, h, self.fps, self.fourcc))
        if (w, h) != (self.width, self.height):
            self.get_logger().warning('Camera không nhận %dx%d, đang chạy %dx%d' % (self.width, self.height, w, h))
        return cap

    def _loop(self):
        cap, fails, warned = None, 0, False
        period = 1.0 / max(self.fps, 1.0)
        while not self._stop.is_set():
            if cap is None:
                cap = self._open()
                if cap is None:
                    if not warned:
                        self.get_logger().error('Không mở được camera %s. Đã "usbipd attach" camera chưa? '
                                                '(ls /dev/video*) Thử lại mỗi 2 s.' % self.device)
                        warned = True
                    time.sleep(2.0)
                    continue
                warned, fails = False, 0
            t0 = time.monotonic()
            ok, frame = cap.read()
            if not ok or frame is None:
                fails += 1
                if fails >= 20:
                    self.get_logger().warning('Camera không trả ảnh, mở lại')
                    cap.release()
                    cap = None
                time.sleep(0.05)
                continue
            fails = 0
            self._publish(frame)
            rest = period - (time.monotonic() - t0)
            if rest > 0:
                time.sleep(rest)
        if cap is not None:
            cap.release()

    def _publish(self, frame):
        stamp = self.get_clock().now().to_msg()
        img = fill_image(Image(), frame, 'bgr8')
        img.header.stamp, img.header.frame_id = stamp, self.frame_id
        self.pub_img.publish(img)
        info = fill_msg(CameraInfo(), self.calib)
        info.header = img.header
        self.pub_info.publish(info)
        if self.pub_jpg.get_subscription_count() > 0:
            ok, buf = cv2.imencode('.jpg', frame, [cv2.IMWRITE_JPEG_QUALITY, self.jpeg_quality])
            if ok:
                c = CompressedImage()
                c.header, c.format, c.data = img.header, 'jpeg', buf.tobytes()
                self.pub_jpg.publish(c)
        self._n += 1
        now = time.monotonic()
        if now - self._t_stat >= 10.0:
            self.get_logger().info('Camera: %.1f ảnh/s' % (self._n / (now - self._t_stat)))
            self._n, self._t_stat = 0, now

    def destroy_node(self):
        self._stop.set()
        self._th.join(timeout=2.0)
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = CameraNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
