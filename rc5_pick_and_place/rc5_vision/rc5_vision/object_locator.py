"""M6: tư thế vật trong base_link từ AprilTag (vỏ ROS, logic nằm ở object_core.py).

Luồng dữ liệu:
  tag_detector  TF camera_fixed_optical_frame -> tag_<id>
  vision.launch static TF base_link -> camera_fixed_optical_frame   (kết quả M5, camera_extrinsics.yaml)
  object_locator (timer rate_hz): lookup_transform(base_link, tag_<id>) cho từng id trong objects.yaml
    -> ObjectFilter (trung vị window số đo, bỏ số đo cũ > max_age)
    -> TF base_link -> object_<id>   (chỉ khi đang thấy: số đo mới nhất < 1 s, và tilt ≤ max_tilt_deg)
    -> /rc5_vision/objects     geometry_msgs/PoseArray (khung base_link, mọi vật đang thấy)
    -> /rc5_vision/object_ids  std_msgs/Int32MultiArray (cùng thứ tự)

    ros2 run rc5_vision object_locator --ros-args --params-file config/vision.yaml
"""
import os

import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Pose, PoseArray, TransformStamped
from rclpy.node import Node
from rclpy.time import Time
from std_msgs.msg import Int32MultiArray
from tf2_ros import Buffer, TransformBroadcaster, TransformException, TransformListener

from rc5_vision.object_core import ObjectFilter, object_quat, tag_to_object

VISIBLE_AGE = 1.0   # s: số đo mới nhất cũ hơn mức này coi như không thấy vật


def load_objects(path):
    """objects.yaml -> {id: {'name': str, 'height': m}}; chiều cao = size[2]."""
    with open(os.path.expanduser(path)) as f:
        data = yaml.safe_load(f) or {}
    out = {}
    for k, v in (data.get('objects') or {}).items():
        out[int(k)] = {'name': str(v.get('name', 'obj_%s' % k)), 'height': float(v['size'][2])}
    return out


class ObjectLocator(Node):
    def __init__(self):
        super().__init__('object_locator')
        p = self.declare_parameter
        path = str(p('objects_file', '').value) or os.path.join(
            get_package_share_directory('rc5_vision'), 'config', 'objects.yaml')
        rate = float(p('rate_hz', 10.0).value)
        max_age = float(p('max_age', 0.5).value)
        window = int(p('window', 5).value)
        max_tilt = float(p('max_tilt_deg', 15.0).value)
        self.base = str(p('base_frame', 'base_link').value)
        self.tag_prefix = str(p('tag_prefix', 'tag_').value)
        self.obj_prefix = str(p('object_prefix', 'object_').value)

        self.objects = load_objects(path)
        self.filters = {i: ObjectFilter(window, max_age, max_tilt) for i in self.objects}
        self.tf_buf = Buffer()
        self.tf_listener = TransformListener(self.tf_buf, self)
        self.tfb = TransformBroadcaster(self)
        self.pub_poses = self.create_publisher(PoseArray, '/rc5_vision/objects', 5)
        self.pub_ids = self.create_publisher(Int32MultiArray, '/rc5_vision/object_ids', 5)
        self.create_timer(1.0 / rate, self.tick)
        self.get_logger().info('object_locator: %d vật từ %s: %s' % (
            len(self.objects), path, ', '.join('%d=%s' % (i, o['name']) for i, o in self.objects.items())))

    def tick(self):
        now_msg = self.get_clock().now()
        now = now_msg.nanoseconds * 1e-9
        pa = PoseArray()
        pa.header.stamp, pa.header.frame_id = now_msg.to_msg(), self.base
        ids = Int32MultiArray()
        for i, obj in self.objects.items():
            f = self.filters[i]
            try:
                tf = self.tf_buf.lookup_transform(self.base, '%s%d' % (self.tag_prefix, i), Time())
                stamp = Time.from_msg(tf.header.stamp).nanoseconds * 1e-9
                tr, ro = tf.transform.translation, tf.transform.rotation
                center, yaw, tilt = tag_to_object((tr.x, tr.y, tr.z), (ro.x, ro.y, ro.z, ro.w), obj['height'])
                f.add(stamp, center, yaw, tilt)
            except TransformException:   # chưa thấy tag hoặc thiếu TF M5: bỏ qua, bộ lọc tự hết hạn
                pass
            res = f.result(now)
            if res is None:
                continue
            center, yaw, tilt, graspable, age = res
            if age >= VISIBLE_AGE:
                continue
            q = object_quat(yaw)
            pose = Pose()
            pose.position.x, pose.position.y, pose.position.z = (float(v) for v in center)
            pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w = (float(v) for v in q)
            pa.poses.append(pose)
            ids.data.append(i)
            if graspable:
                t = TransformStamped()
                t.header = pa.header
                t.child_frame_id = '%s%d' % (self.obj_prefix, i)
                t.transform.translation.x = pose.position.x
                t.transform.translation.y = pose.position.y
                t.transform.translation.z = pose.position.z
                t.transform.rotation = pose.orientation
                self.tfb.sendTransform(t)
            else:
                self.get_logger().warn('%s (id %d) nghiêng %.1f° > %.0f°, không phát TF' % (
                    obj['name'], i, tilt, f.max_tilt_deg), throttle_duration_sec=2.0)
        self.pub_poses.publish(pa)
        self.pub_ids.publish(ids)


def main():
    rclpy.init()
    node = ObjectLocator()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
