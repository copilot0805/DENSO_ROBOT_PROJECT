#!/usr/bin/env python3
"""Chuyển góc khớp thật của RC5 thành /joint_states để robot ảo đi theo robot thật.

Vào : /rc5/curjnt_deg  (std_msgs/Float64MultiArray, 6 giá trị, độ, do rs232_bridge_node phát)
Ra  : /joint_states    (sensor_msgs/JointState, rad, joint_1 đến joint_6 và khớp kẹp)

Chưa có phản hồi từ kẹp thật nên khớp kẹp phát giá trị cố định theo tham số gripper_rad.
"""
import math

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray

ARM_JOINTS = [f'joint_{i}' for i in range(1, 7)]


class CurjntToJointStates(Node):
    def __init__(self):
        super().__init__('curjnt_to_joint_states')
        self.declare_parameter('in_topic', '/rc5/curjnt_deg')
        self.declare_parameter('out_topic', '/joint_states')
        self.declare_parameter('gripper_joint', 'gripper_gear_right_joint')
        self.declare_parameter('gripper_rad', 0.087266)  # 0.087266 = kẹp đóng, 1.48353 = mở

        in_topic = self.get_parameter('in_topic').value
        out_topic = self.get_parameter('out_topic').value
        self._gripper_joint = self.get_parameter('gripper_joint').value
        self._gripper_rad = float(self.get_parameter('gripper_rad').value)

        self._pub = self.create_publisher(JointState, out_topic, 10)
        self.create_subscription(Float64MultiArray, in_topic, self._on_curjnt, 10)
        self.get_logger().info(f'{in_topic} (độ) -> {out_topic} (rad)')

    def _on_curjnt(self, msg: Float64MultiArray) -> None:
        if len(msg.data) < 6:
            self.get_logger().warn(f'CURJNT chỉ có {len(msg.data)} giá trị, bỏ qua')
            return
        js = JointState()
        js.header.stamp = self.get_clock().now().to_msg()
        js.name = ARM_JOINTS + [self._gripper_joint]
        js.position = [math.radians(v) for v in msg.data[:6]] + [self._gripper_rad]
        self._pub.publish(js)


def main(args=None):
    rclpy.init(args=args)
    node = CurjntToJointStates()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
