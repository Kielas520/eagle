#!/usr/bin/env python3
"""ROS2 RViz 3D 可视化。

用法:
    source /opt/ros/humble/setup.bash
    python main_viz.py

自动加载最新标定 TF + 启动 RViz markers 节点。
"""
from __future__ import annotations

import sys
from pathlib import Path

_EMB = Path(__file__).resolve().parent
for d in (_EMB / "src", _EMB / "lib"):
    if str(d) not in sys.path:
        sys.path.insert(0, str(d))


def main() -> int:
    try:
        import rclpy
        from rclpy.node import Node
    except ImportError:
        print("ROS2 Humble 不可用。请 source /opt/ros/humble/setup.bash")
        return 1

    rclpy.init()
    node = Node("eagle_viz_node")
    node.get_logger().info("Eagle 3D Viz starting...")

    from src.ros2_bridge.static_tf import publish_handeye_tf
    publish_handeye_tf(node)

    node.get_logger().info("TF published. 在 RViz 中设置 Fixed Frame = base_Link")
    node.get_logger().info("按 Ctrl+C 退出")

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
