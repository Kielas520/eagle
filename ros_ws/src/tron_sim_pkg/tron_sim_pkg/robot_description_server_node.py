#!/usr/bin/env python3
"""发布 /robot_description 供 RViz RobotModel 使用。"""

from __future__ import annotations

from pathlib import Path

import rclpy
from ament_index_python.packages import get_package_share_directory
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String


class RobotDescriptionServer(Node):
    def __init__(self) -> None:
        super().__init__("robot_description_server")
        urdf_path = Path(get_package_share_directory("tron_description")) / "urdf" / "tron2_sim.urdf"
        self._xml = urdf_path.read_text(encoding="utf-8")
        # 兼容旧 URDF 中残留的 robot_description 路径
        self._xml = self._xml.replace(
            "package://robot_description/tron2/DACH_TRON2A/meshes/",
            "package://tron_description/meshes/",
        )
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self._pub = self.create_publisher(String, "/robot_description", qos)
        self._publish()
        self.create_timer(2.0, self._publish)
        self.get_logger().info(f"robot_description_server ready ({len(self._xml)} bytes)")

    def _publish(self) -> None:
        msg = String()
        msg.data = self._xml
        self._pub.publish(msg)


def main() -> None:
    rclpy.init()
    node = RobotDescriptionServer()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
