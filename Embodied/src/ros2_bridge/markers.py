"""RViz 可视化 markers：物体球 + 相机视锥。

替代原 ros_ws/src/eagle_viz_pkg。
"""
from __future__ import annotations

try:
    import rclpy
    from geometry_msgs.msg import Point, Pose
    from rclpy.node import Node
    from visualization_msgs.msg import Marker, MarkerArray
    ROS_AVAILABLE = True
except ImportError:
    ROS_AVAILABLE = False


def _make_sphere_marker(
    node: Node, marker_id: int, xyz: tuple[float, float, float],
    frame_id: str = "base_Link", radius: float = 0.03,
    color: tuple[float, float, float, float] = (0.0, 1.0, 0.0, 0.8),
) -> Marker:
    m = Marker()
    m.header.frame_id = frame_id
    m.header.stamp = node.get_clock().now().to_msg()
    m.ns = "eagle_objects"
    m.id = marker_id
    m.type = Marker.SPHERE
    m.action = Marker.ADD
    m.pose.position = Point(x=xyz[0], y=xyz[1], z=xyz[2])
    m.scale.x = m.scale.y = m.scale.z = radius * 2
    m.color.r, m.color.g, m.color.b, m.color.a = color
    return m


class ObjectMarkerPublisher:
    """发布物体位置为 RViz 球体。"""

    def __init__(self, node: Node, frame_id: str = "base_Link") -> None:
        if not ROS_AVAILABLE:
            raise ImportError("ROS2 not available")
        self._node = node
        self._frame_id = frame_id
        self._pub = node.create_publisher(MarkerArray, "/eagle/object_pose_markers", 10)

    def publish(self, positions: list[tuple[float, float, float]]) -> None:
        arr = MarkerArray()
        for i, xyz in enumerate(positions):
            arr.markers.append(_make_sphere_marker(self._node, i, xyz, self._frame_id))
        self._pub.publish(arr)
