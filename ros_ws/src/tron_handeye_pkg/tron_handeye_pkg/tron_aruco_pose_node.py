#!/usr/bin/env python3
"""ArUco 位姿发布（手眼标定用）。

实现与 ~/handeye_calibration handeye_camera/opencv_aruco_pose_node 对齐：
  - OpenCV 默认 DetectorParameters
  - detectMarkers(bgr) + 取面积最大的 marker
  - solvePnP(..., SOLVEPNP_ITERATIVE)
  - 无 reproj/时序/多路预处理等额外门控
"""

from __future__ import annotations

import cv2
import numpy as np
import rclpy
import tf_transformations as tf_trans
from cv_bridge import CvBridge, CvBridgeError
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from sensor_msgs.msg import CameraInfo, Image

DICT_MAP = {
    "DICT_4X4_50": cv2.aruco.DICT_4X4_50,
    "DICT_4X4_100": cv2.aruco.DICT_4X4_100,
    "DICT_4X4_250": cv2.aruco.DICT_4X4_250,
    "DICT_4X4_1000": cv2.aruco.DICT_4X4_1000,
    "DICT_5X5_1000": cv2.aruco.DICT_5X5_1000,
}


class TronArucoPoseNode(Node):
    def __init__(self) -> None:
        super().__init__("tron_aruco_pose_node")

        self.declare_parameter("image", "/rgb/image_raw")
        self.declare_parameter("camera_info", "/rgb/camera_info")
        self.declare_parameter("pose_topic", "/aruco_single/pose")
        self.declare_parameter("result_topic", "/aruco_single/result")
        self.declare_parameter("marker_id", 0)
        self.declare_parameter("marker_size", 0.064)
        self.declare_parameter("dictionary", "DICT_4X4_1000")
        self.declare_parameter("camera_frame", "rgb_camera_link")

        self.image_topic = str(self.get_parameter("image").value)
        self.camera_info_topic = str(self.get_parameter("camera_info").value)
        self.pose_topic = str(self.get_parameter("pose_topic").value)
        self.result_topic = str(self.get_parameter("result_topic").value)
        self.marker_id = int(self.get_parameter("marker_id").value)
        self.marker_size = float(self.get_parameter("marker_size").value)
        dict_name = str(self.get_parameter("dictionary").value)
        self.camera_frame = str(self.get_parameter("camera_frame").value)

        if dict_name not in DICT_MAP:
            raise ValueError(f"Unsupported dictionary: {dict_name}")

        self._bridge = CvBridge()
        self._pose_pub = self.create_publisher(PoseStamped, self.pose_topic, 10)
        self._result_pub = self.create_publisher(Image, self.result_topic, 2)
        self._cam_k: np.ndarray | None = None
        self._cam_d: np.ndarray | None = None

        aruco_dict = cv2.aruco.getPredefinedDictionary(DICT_MAP[dict_name])
        self._detector = cv2.aruco.ArucoDetector(aruco_dict, cv2.aruco.DetectorParameters())

        self.create_subscription(CameraInfo, self.camera_info_topic, self._on_camera_info, 1)
        self.create_subscription(Image, self.image_topic, self._on_image, 2)

        self.get_logger().info(
            f"tron_aruco_pose_node (handeye 同款): id={self.marker_id} "
            f"size={self.marker_size:.3f} dict={dict_name} image={self.image_topic}"
        )

    def _on_camera_info(self, msg: CameraInfo) -> None:
        self._cam_k = np.array(msg.k, dtype=np.float64).reshape(3, 3)
        self._cam_d = np.array(msg.d, dtype=np.float64)

    def _select_largest_marker(
        self, corners: list, ids: np.ndarray
    ) -> tuple[np.ndarray | None, int, float]:
        """与 opencv_aruco_pose_node 一致：取面积最大的 marker。"""
        max_area = -1.0
        max_idx = -1
        for idx in range(len(ids)):
            c = corners[idx][0].astype(np.float32)
            if c is None or len(c) < 3:
                continue
            area = float(cv2.contourArea(c))
            if area > max_area:
                max_area = area
                max_idx = idx
        if max_idx < 0:
            return None, -1, max_area
        return corners[max_idx][0].astype(np.float32), int(ids[max_idx][0]), max_area

    def _on_image(self, msg: Image) -> None:
        if self._cam_k is None:
            return
        try:
            bgr = self._bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
        except CvBridgeError as exc:
            self.get_logger().error(f"cv_bridge error: {exc}", throttle_duration_sec=5.0)
            return

        corners, ids, _rej = self._detector.detectMarkers(bgr)
        vis = bgr.copy()
        if ids is not None and len(ids) > 0:
            cv2.aruco.drawDetectedMarkers(vis, corners, ids)
            c, detected_id, max_area = self._select_largest_marker(corners, ids)
            if c is not None:
                cv2.polylines(vis, [c.astype(np.int32)], True, (0, 0, 255), 2)
                cv2.putText(
                    vis,
                    f"Target ID: {detected_id} Area: {int(max_area)}",
                    (int(c[0][0]), int(c[0][1]) - 10),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.5,
                    (0, 0, 255),
                    2,
                )
                half = self.marker_size * 0.5
                obj_pts = np.array(
                    [
                        [-half, half, 0.0],
                        [half, half, 0.0],
                        [half, -half, 0.0],
                        [-half, -half, 0.0],
                    ],
                    dtype=np.float64,
                )
                ok, rvec, tvec = cv2.solvePnP(
                    obj_pts, c, self._cam_k, self._cam_d, flags=cv2.SOLVEPNP_ITERATIVE
                )
                if ok:
                    cv2.drawFrameAxes(
                        vis, self._cam_k, self._cam_d, rvec, tvec, self.marker_size * 0.6
                    )
                    self._publish_pose(msg.header.stamp, tvec.flatten(), rvec.flatten())

        try:
            out = self._bridge.cv2_to_imgmsg(vis, encoding="bgr8")
            out.header = msg.header
            self._result_pub.publish(out)
        except CvBridgeError:
            pass

    def _publish_pose(self, stamp, tvec: np.ndarray, rvec: np.ndarray) -> None:
        pose = PoseStamped()
        pose.header.stamp = stamp
        pose.header.frame_id = self.camera_frame
        pose.pose.position.x = float(tvec[0])
        pose.pose.position.y = float(tvec[1])
        pose.pose.position.z = float(tvec[2])
        rot_m, _ = cv2.Rodrigues(rvec)
        T = np.eye(4, dtype=np.float64)
        T[:3, :3] = rot_m
        qx, qy, qz, qw = tf_trans.quaternion_from_matrix(T)
        pose.pose.orientation.x = float(qx)
        pose.pose.orientation.y = float(qy)
        pose.pose.orientation.z = float(qz)
        pose.pose.orientation.w = float(qw)
        self._pose_pub.publish(pose)


def main() -> None:
    rclpy.init()
    node = TronArucoPoseNode()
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
