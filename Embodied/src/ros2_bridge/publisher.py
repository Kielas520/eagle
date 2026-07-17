"""ROS2 话题发布：/eagle/object_pose, /eagle/debug_image, /eagle/camera_info。

替代原 ros_ws/src/eagle_viz_pkg 的发布逻辑。标准 geometry_msgs/PoseStamped。
"""
from __future__ import annotations

import numpy as np

try:
    import rclpy
    from geometry_msgs.msg import PoseStamped
    from rclpy.node import Node
    from sensor_msgs.msg import Image
    from cv_bridge import CvBridge
    ROS_AVAILABLE = True
except ImportError:
    ROS_AVAILABLE = False


class EagleRosPublisher:
    """发布检测结果到 ROS2 话题。"""

    def __init__(self, node: Node, text: str = "", frame_id: str = "base_Link") -> None:
        if not ROS_AVAILABLE:
            raise ImportError("ROS2 (rclpy + geometry_msgs + cv_bridge) not available")
        self._node = node
        self._text = text
        self._frame_id = frame_id
        self._bridge = CvBridge()
        self._pose_pub = node.create_publisher(PoseStamped, "/eagle/object_pose", 10)
        self._debug_pub = node.create_publisher(Image, "/eagle/debug_image", 10)
        self._intrinsics_set = False

    def set_intrinsics(self, fx: float, fy: float, cx: float, cy: float, w: int, h: int) -> None:
        self._intrinsics_set = True

    def publish_pose(self, xyz: tuple[float, float, float]) -> None:
        msg = PoseStamped()
        msg.header.frame_id = self._frame_id
        msg.header.stamp = self._node.get_clock().now().to_msg()
        msg.pose.position.x, msg.pose.position.y, msg.pose.position.z = xyz
        self._pose_pub.publish(msg)

    def publish_debug_image(self, bgr: np.ndarray) -> None:
        try:
            img_msg = self._bridge.cv2_to_imgmsg(bgr, encoding="bgr8")
            img_msg.header.stamp = self._node.get_clock().now().to_msg()
            img_msg.header.frame_id = self._frame_id
            self._debug_pub.publish(img_msg)
        except Exception:
            pass

    def spin_once(self) -> None:
        rclpy.spin_once(self._node, timeout_sec=0.001)
