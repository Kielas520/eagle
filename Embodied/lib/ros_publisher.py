"""ROS2 话题发布封装，供 run/detect_kinect_live_3d.py 使用（参考 Magpie topic 约定）。

发布 Topic:
  /eagle/object_pose          eagle_interfaces/ObjectPoseArray
  /eagle/debug_image          sensor_msgs/Image
  /eagle/camera_info          sensor_msgs/CameraInfo

发布 TF:
  base_link 与 camera_color_optical_frame 由 base_frame_node 发布单位 TF
  （检测位姿直接使用 base_link，与光学系重合）
"""

from __future__ import annotations

from typing import TYPE_CHECKING

import numpy as np

if TYPE_CHECKING:
    from PIL import Image as PILImage

try:
    import rclpy
    from rclpy.node import Node
    from cv_bridge import CvBridge
    from geometry_msgs.msg import Pose, TransformStamped
    from sensor_msgs.msg import CameraInfo, Image as RosImage
    from tf2_ros import TransformBroadcaster
    from eagle_interfaces.msg import ObjectPose, ObjectPoseArray

    ROS_AVAILABLE = True
except ImportError:
    ROS_AVAILABLE = False


class EagleRosPublisher:
    """在 run/detect_kinect_live_3d 主循环中调用 publish() 即可。"""

    def __init__(
        self,
        label: str,
        frame_id: str = "camera_color_optical_frame",
        node_name: str = "eagle_kinect_live_3d",
    ) -> None:
        if not ROS_AVAILABLE:
            raise RuntimeError(
                "ROS2 依赖未安装。请先 source /opt/ros/humble/setup.bash 并安装 ROS2 依赖。"
            )

        if not rclpy.ok():
            rclpy.init()

        self._node = Node(node_name)
        self._label = label
        self._frame_id = frame_id
        self._bridge = CvBridge()
        self._tf_broadcaster = TransformBroadcaster(self._node)

        self._pose_pub = self._node.create_publisher(ObjectPoseArray, "/eagle/object_pose", 10)
        self._image_pub = self._node.create_publisher(RosImage, "/eagle/debug_image", 10)
        self._info_pub = self._node.create_publisher(CameraInfo, "/eagle/camera_info", 10)
        self._publish_object_tf = False  # 避免 RViz 里 TF 轴叠在一起

        self._fx = self._fy = self._cx = self._cy = 0.0
        self._img_w = self._img_h = 0
        self._node.get_logger().info(
            f"ROS 发布已启用，frame={frame_id}，topic 前缀 /eagle/"
        )

    def set_intrinsics(
        self,
        fx: float,
        fy: float,
        cx: float,
        cy: float,
        width: int,
        height: int,
    ) -> None:
        self._fx, self._fy, self._cx, self._cy = fx, fy, cx, cy
        self._img_w, self._img_h = width, height

        info = CameraInfo()
        info.header.frame_id = self._frame_id
        info.width = width
        info.height = height
        info.k = [fx, 0.0, cx, 0.0, fy, cy, 0.0, 0.0, 1.0]
        info.p = [fx, 0.0, cx, 0.0, 0.0, fy, cy, 0.0, 0.0, 0.0, 1.0, 0.0]
        info.distortion_model = "plumb_bob"
        self._info_pub.publish(info)

    def publish(
        self,
        vis_rgb: "PILImage",
        boxes: list[dict],
        xyz_list: list[tuple[float, float, float] | None],
    ) -> None:
        stamp = self._node.get_clock().now().to_msg()

        pose_array = ObjectPoseArray()
        pose_array.header.stamp = stamp
        pose_array.header.frame_id = self._frame_id

        for i, (box, xyz) in enumerate(zip(boxes, xyz_list)):
            if xyz is None:
                continue
            x, y, z = xyz
            tid = box.get("track_id")
            bid = box.get("business_id")
            suffix = str(int(bid)) if bid is not None else (
                str(int(tid)) if tid is not None else str(i)
            )
            obj = ObjectPose()
            obj.header.stamp = stamp
            obj.header.frame_id = self._frame_id
            obj.item = f"{self._label}_{suffix}"
            obj.pose.position.x = float(x)
            obj.pose.position.y = float(y)
            obj.pose.position.z = float(z)
            obj.pose.orientation.w = 1.0
            pose_array.objects.append(obj)

            if self._publish_object_tf:
                tf_msg = TransformStamped()
                tf_msg.header.stamp = stamp
                tf_msg.header.frame_id = self._frame_id
                tf_msg.child_frame_id = obj.item
                tf_msg.transform.translation.x = float(x)
                tf_msg.transform.translation.y = float(y)
                tf_msg.transform.translation.z = float(z)
                tf_msg.transform.rotation.w = 1.0
                self._tf_broadcaster.sendTransform(tf_msg)

        self._pose_pub.publish(pose_array)

        vis_bgr = np.array(vis_rgb)[:, :, ::-1]
        img_msg = self._bridge.cv2_to_imgmsg(vis_bgr, encoding="bgr8")
        img_msg.header.stamp = stamp
        img_msg.header.frame_id = self._frame_id
        self._image_pub.publish(img_msg)

        rclpy.spin_once(self._node, timeout_sec=0)

    def close(self) -> None:
        self._node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


def is_ros_available() -> bool:
    return ROS_AVAILABLE
