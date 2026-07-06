#!/usr/bin/env python3
"""发布相机光学坐标系静态 TF（camera_link → camera_color_optical_frame）。"""

import math

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import TransformStamped
from tf2_ros import StaticTransformBroadcaster


class CameraStaticTfNode(Node):

    def __init__(self):
        super().__init__("eagle_camera_static_tf")
        self.declare_parameter("parent_frame", "camera_link")
        self.declare_parameter("child_frame", "camera_color_optical_frame")
        parent = self.get_parameter("parent_frame").value
        child = self.get_parameter("child_frame").value

        t = TransformStamped()
        t.header.stamp = self.get_clock().now().to_msg()
        t.header.frame_id = parent
        t.child_frame_id = child
        # REP-103: camera_link (Z up, X forward) → optical (Z forward, X right, Y down)
        t.transform.translation.x = 0.0
        t.transform.translation.y = 0.0
        t.transform.translation.z = 0.0
        t.transform.rotation.x = -0.5
        t.transform.rotation.y = 0.5
        t.transform.rotation.z = -0.5
        t.transform.rotation.w = 0.5

        self._broadcaster = StaticTransformBroadcaster(self)
        self._broadcaster.sendTransform(t)
        self.get_logger().info(f"已发布静态 TF: {parent} → {child}")


def main(args=None):
    rclpy.init(args=args)
    node = CameraStaticTfNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
