#!/usr/bin/env python3
"""Nhận AprilTag trong ảnh camera, tính tư thế từng tag trong khung quang học camera.

Đăng ký: /camera/image_raw, /camera/camera_info (cần đã hiệu chuẩn để có tư thế; chưa hiệu chuẩn thì chỉ có id).
Phát:
  TF  camera_optical_frame -> tag_<id>         (RViz: thêm display TF; khung cố định base_link)
  /rc5_vision/tags        geometry_msgs/PoseArray  (khung camera, cùng thứ tự với tag_ids)
  /rc5_vision/tag_ids     std_msgs/Int32MultiArray
  /rc5_vision/debug_image sensor_msgs/Image        (khung tag, id, trục, khoảng cách)

Tham số: family (36h11), tag_size (m, cạnh ô vuông đen), tag_sizes ("id:m,id:m" cho tag khác cỡ),
max_rate_hz, publish_tf, debug_image, tf_prefix.
"""
import time

import cv2
import rclpy
from geometry_msgs.msg import Pose, PoseArray, TransformStamped
from rclpy.node import Node
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import Int32MultiArray
from tf2_ros import TransformBroadcaster

from rc5_vision.calib_io import fill_image, image_to_array
from rc5_vision.tag_core import detect_tags, draw, make_detector, rvec_to_quat


def parse_sizes(text):
    """'0:0.05, 3:0.03' -> {0: 0.05, 3: 0.03}."""
    out = {}
    for part in (text or '').split(','):
        part = part.strip()
        if not part:
            continue
        k, _, v = part.partition(':')
        out[int(k)] = float(v)
    return out


class TagDetector(Node):
    def __init__(self):
        super().__init__('tag_detector')
        p = self.declare_parameter
        self.family = str(p('family', '36h11').value)
        self.tag_size = float(p('tag_size', 0.05).value)
        self.sizes = parse_sizes(str(p('tag_sizes', '').value))
        self.period = 1.0 / max(float(p('max_rate_hz', 10.0).value), 0.1)
        self.publish_tf = bool(p('publish_tf', True).value)
        self.debug = bool(p('debug_image', True).value)
        self.prefix = str(p('tf_prefix', 'tag_').value)
        self.detect = make_detector(self.family)
        self.K = self.D = None
        self.cam_frame = 'camera_optical_frame'
        self._last = 0.0
        self._warned = False
        self._seen = set()
        self.create_subscription(CameraInfo, '/camera/camera_info', self._on_info, 5)
        self.create_subscription(Image, '/camera/image_raw', self._on_image, 1)
        self.pub_poses = self.create_publisher(PoseArray, '/rc5_vision/tags', 5)
        self.pub_ids = self.create_publisher(Int32MultiArray, '/rc5_vision/tag_ids', 5)
        self.pub_dbg = self.create_publisher(Image, '/rc5_vision/debug_image', 2)
        self.tfb = TransformBroadcaster(self)
        self.get_logger().info('Nhận AprilTag %s, cạnh mặc định %.1f mm%s' % (
            self.family, self.tag_size * 1000, (', riêng: %s' % self.sizes) if self.sizes else ''))

    def _on_info(self, msg):
        if msg.k[0] > 0.0:
            self.K, self.D = list(msg.k), list(msg.d)
        else:
            self.K = self.D = None
        if msg.header.frame_id:
            self.cam_frame = msg.header.frame_id

    def _on_image(self, msg):
        now = time.monotonic()
        if now - self._last < self.period:
            return
        self._last = now
        if self.K is None and not self._warned:
            self.get_logger().warning('camera_info chưa hiệu chuẩn (K = 0): chỉ nhận id, chưa có tư thế tag')
            self._warned = True
        try:
            img, enc = image_to_array(msg)
        except ValueError as e:
            self.get_logger().error(str(e), throttle_duration_sec=5.0)
            return
        gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY) if img.ndim == 3 else img
        dets = detect_tags(gray, self.detect, self.K, self.D, self.tag_size, self.sizes)
        frame = msg.header.frame_id or self.cam_frame
        pa = PoseArray()
        pa.header.stamp, pa.header.frame_id = msg.header.stamp, frame
        ids = Int32MultiArray()
        for d in dets:
            if d.id not in self._seen:
                self._seen.add(d.id)
                self.get_logger().info('Thấy tag id %d%s' % (d.id, '' if d.tvec is None else
                                       ' cách camera %.0f mm' % (sum(v * v for v in d.tvec) ** 0.5 * 1000)))
            if d.tvec is None:
                continue
            q = rvec_to_quat(d.rvec)
            pose = Pose()
            pose.position.x, pose.position.y, pose.position.z = (float(v) for v in d.tvec)
            pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w = q
            pa.poses.append(pose)
            ids.data.append(d.id)
            if self.publish_tf:
                t = TransformStamped()
                t.header = pa.header
                t.child_frame_id = '%s%d' % (self.prefix, d.id)
                t.transform.translation.x, t.transform.translation.y, t.transform.translation.z = \
                    pose.position.x, pose.position.y, pose.position.z
                t.transform.rotation = pose.orientation
                self.tfb.sendTransform(t)
        self.pub_poses.publish(pa)
        self.pub_ids.publish(ids)
        if self.debug and self.pub_dbg.get_subscription_count() > 0:
            out = img.copy() if img.ndim == 3 else cv2.cvtColor(img, cv2.COLOR_GRAY2BGR)
            draw(out, dets, self.K, self.D)
            if self.K is None:
                cv2.putText(out, 'CHUA HIEU CHUAN CAMERA', (10, 25), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 0, 255), 2)
            dbg = fill_image(Image(), out, 'bgr8')
            dbg.header = msg.header
            self.pub_dbg.publish(dbg)


def main(args=None):
    rclpy.init(args=args)
    try:
        node = TagDetector()
    except (RuntimeError, ValueError) as e:
        print('[tag_detector] %s' % e)
        rclpy.try_shutdown()
        return 1
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
