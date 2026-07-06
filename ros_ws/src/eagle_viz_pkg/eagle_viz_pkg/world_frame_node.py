#!/usr/bin/env python3
"""发布 world → camera_color_optical_frame 静态 TF。

world 坐标系（Z 向上）：
  - 原点在地面（相机正下方）
  - 相机在 (0, 0, camera_height_m)，默认见 config/object_pose_marker.yaml

相机光学系 (x, y, z) 转 world：
  world_x = x
  world_y = y
  world_z = camera_height_m - z
"""

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import TransformStamped
from tf2_ros import StaticTransformBroadcaster


def optical_to_world(x: float, y: float, z: float, camera_height: float):
    return x, y, camera_height - z


class WorldFrameNode(Node):

    def __init__(self):
        super().__init__("eagle_world_frame")
        self.declare_parameter("world_frame", "world")
        self.declare_parameter("camera_frame", "camera_color_optical_frame")
        self.declare_parameter("camera_height_m", 1.525)

        self._world = self.get_parameter("world_frame").value
        self._camera = self.get_parameter("camera_frame").value
        self._height = self.get_parameter("camera_height_m").value

        t = TransformStamped()
        t.header.stamp = self.get_clock().now().to_msg()
        t.header.frame_id = self._world
        t.child_frame_id = self._camera
        t.transform.translation.x = 0.0
        t.transform.translation.y = 0.0
        t.transform.translation.z = float(self._height)
        t.transform.rotation.x = 0.0
        t.transform.rotation.y = 0.0
        t.transform.rotation.z = 0.0
        t.transform.rotation.w = 1.0

        self._broadcaster = StaticTransformBroadcaster(self)
        self._broadcaster.sendTransform(t)
        self.get_logger().info(
            f"world 原点在地面，相机高度 {self._height:.2f}m, "
            f"TF {self._world} → {self._camera}"
        )


def safe_shutdown():
    if rclpy.ok():
        rclpy.shutdown()


def main(args=None):
    rclpy.init(args=args)
    node = WorldFrameNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        safe_shutdown()


if __name__ == "__main__":
    main()
