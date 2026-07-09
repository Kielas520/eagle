#!/usr/bin/env python3
"""ArUco 位姿发布（手眼标定用）。

改进：
  - 只跟踪配置的 marker_id
  - 角点亚像素 + IPPE_SQUARE PnP
  - 重投影误差 / 最小面积 / 时序跳变门控，抑制键盘等误识别
"""

from __future__ import annotations

import time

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


def _make_detector(
    dict_name: str,
    min_marker_perimeter_rate: float,
    error_correction_rate: float,
) -> cv2.aruco.ArucoDetector:
    aruco_dict = cv2.aruco.getPredefinedDictionary(DICT_MAP[dict_name])
    params = cv2.aruco.DetectorParameters()
    params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
    params.adaptiveThreshWinSizeMin = 3
    params.adaptiveThreshWinSizeMax = 23
    params.adaptiveThreshWinSizeStep = 10
    params.minMarkerPerimeterRate = float(min_marker_perimeter_rate)
    params.maxMarkerPerimeterRate = 4.0
    params.maxErroneousBitsInBorderRate = 0.25
    params.errorCorrectionRate = float(error_correction_rate)
    params.minDistanceToBorder = 3
    params.minOtsuStdDev = 5.0
    return cv2.aruco.ArucoDetector(aruco_dict, params)


def _marker_object_points(marker_size: float) -> np.ndarray:
    half = marker_size * 0.5
    return np.array(
        [[-half, half, 0.0], [half, half, 0.0], [half, -half, 0.0], [-half, -half, 0.0]],
        dtype=np.float64,
    )


def _solve_marker_pnp(
    corners: np.ndarray,
    marker_size: float,
    cam_k: np.ndarray,
    cam_d: np.ndarray,
) -> tuple[bool, np.ndarray, np.ndarray]:
    obj_pts = _marker_object_points(marker_size)
    img_pts = corners.reshape(-1, 2).astype(np.float64)
    flags = getattr(cv2, "SOLVEPNP_IPPE_SQUARE", cv2.SOLVEPNP_ITERATIVE)
    ok, rvec, tvec = cv2.solvePnP(obj_pts, img_pts, cam_k, cam_d, flags=flags)
    return bool(ok), rvec, tvec


def _reproj_error_px(
    corners: np.ndarray,
    marker_size: float,
    rvec: np.ndarray,
    tvec: np.ndarray,
    cam_k: np.ndarray,
    cam_d: np.ndarray,
) -> float:
    obj_pts = _marker_object_points(marker_size)
    img_pts = corners.reshape(-1, 2).astype(np.float64)
    proj, _ = cv2.projectPoints(obj_pts, rvec, tvec, cam_k, cam_d)
    proj = proj.reshape(-1, 2)
    return float(np.mean(np.linalg.norm(proj - img_pts, axis=1)))


def _quad_area_px(corners: np.ndarray) -> float:
    return float(abs(cv2.contourArea(corners.astype(np.float32))))


def _quad_squareness(corners: np.ndarray) -> float:
    """1.0=完美正方形，越小越不像 ArUco 外框。"""
    pts = corners.reshape(4, 2).astype(np.float64)
    d = [float(np.linalg.norm(pts[(i + 1) % 4] - pts[i])) for i in range(4)]
    if min(d) <= 1e-6:
        return 0.0
    return float(min(d) / max(d))


def _quat_from_rvec(rvec: np.ndarray) -> np.ndarray:
    rot_m, _ = cv2.Rodrigues(rvec)
    T = np.eye(4, dtype=np.float64)
    T[:3, :3] = rot_m
    return np.array(tf_trans.quaternion_from_matrix(T), dtype=np.float64)


def _quat_continuous(q_new: np.ndarray, q_prev: np.ndarray | None) -> np.ndarray:
    if q_prev is None:
        return q_new
    if float(np.dot(q_new, q_prev)) < 0.0:
        return -q_new
    return q_new


def _quat_angle_deg(q_a: np.ndarray, q_b: np.ndarray) -> float:
    qa = q_a / max(np.linalg.norm(q_a), 1e-12)
    qb = q_b / max(np.linalg.norm(q_b), 1e-12)
    dot = min(1.0, abs(float(np.dot(qa, qb))))
    return float(np.degrees(2.0 * np.arccos(dot)))


class TronArucoPoseNode(Node):
    def __init__(self) -> None:
        super().__init__("tron_aruco_pose_node")

        self.declare_parameter("image", "/rgb/image_raw")
        self.declare_parameter("camera_info", "/rgb/camera_info")
        self.declare_parameter("pose_topic", "/aruco_single/pose")
        self.declare_parameter("result_topic", "/aruco_single/result")
        self.declare_parameter("marker_id", 0)
        self.declare_parameter("marker_size", 0.10)
        self.declare_parameter("dictionary", "DICT_4X4_1000")
        self.declare_parameter("camera_frame", "rgb_camera_link")
        self.declare_parameter("min_marker_perimeter_rate", 0.05)
        self.declare_parameter("error_correction_rate", 0.45)
        self.declare_parameter("min_marker_area_px", 900.0)
        self.declare_parameter("min_squareness", 0.65)
        self.declare_parameter("max_reproj_error_px", 3.5)
        self.declare_parameter("max_pose_jump_m", 0.06)
        self.declare_parameter("max_angle_jump_deg", 20.0)
        self.declare_parameter("draw_all_detections", False)
        self.declare_parameter("publish_rejected_overlay", True)
        self.declare_parameter("result_max_fps", 10.0)
        self.declare_parameter("result_scale", 0.5)

        self.image_topic = str(self.get_parameter("image").value)
        self.camera_info_topic = str(self.get_parameter("camera_info").value)
        self.pose_topic = str(self.get_parameter("pose_topic").value)
        self.result_topic = str(self.get_parameter("result_topic").value)
        self.marker_id = int(self.get_parameter("marker_id").value)
        self.marker_size = float(self.get_parameter("marker_size").value)
        dict_name = str(self.get_parameter("dictionary").value)
        self.camera_frame = str(self.get_parameter("camera_frame").value)
        self.min_marker_area_px = float(self.get_parameter("min_marker_area_px").value)
        self.min_squareness = float(self.get_parameter("min_squareness").value)
        self.max_reproj_error_px = float(self.get_parameter("max_reproj_error_px").value)
        self.max_pose_jump_m = float(self.get_parameter("max_pose_jump_m").value)
        self.max_angle_jump_deg = float(self.get_parameter("max_angle_jump_deg").value)
        self.draw_all_detections = bool(self.get_parameter("draw_all_detections").value)
        self.publish_rejected_overlay = bool(self.get_parameter("publish_rejected_overlay").value)
        self.result_max_fps = max(1.0, float(self.get_parameter("result_max_fps").value))
        self.result_scale = float(self.get_parameter("result_scale").value)
        self._last_result_pub_mono = 0.0

        if dict_name not in DICT_MAP:
            raise ValueError(f"Unsupported dictionary: {dict_name}")

        self._bridge = CvBridge()
        self._detector = _make_detector(
            dict_name,
            float(self.get_parameter("min_marker_perimeter_rate").value),
            float(self.get_parameter("error_correction_rate").value),
        )
        self._pose_pub = self.create_publisher(PoseStamped, self.pose_topic, 10)
        self._result_pub = self.create_publisher(Image, self.result_topic, 2)
        self._cam_k: np.ndarray | None = None
        self._cam_d: np.ndarray | None = None
        self._q_prev: np.ndarray | None = None
        self._t_prev: np.ndarray | None = None

        self.create_subscription(CameraInfo, self.camera_info_topic, self._on_camera_info, 1)
        self.create_subscription(Image, self.image_topic, self._on_image, 2)

        self.get_logger().info(
            f"tron_aruco_pose_node: id={self.marker_id} size={self.marker_size:.3f}m "
            f"reproj<{self.max_reproj_error_px}px area>{self.min_marker_area_px:.0f}px "
            f"jump<{self.max_pose_jump_m*1000:.0f}mm result={self.result_max_fps:.0f}fps "
            f"scale={self.result_scale:.2f}"
        )

    def _on_camera_info(self, msg: CameraInfo) -> None:
        self._cam_k = np.array(msg.k, dtype=np.float64).reshape(3, 3)
        self._cam_d = np.array(msg.d, dtype=np.float64)

    def _refine_corners(self, gray: np.ndarray, corners: np.ndarray) -> np.ndarray:
        refined = corners.reshape(-1, 1, 2).astype(np.float32)
        criteria = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 0.001)
        cv2.cornerSubPix(gray, refined, winSize=(5, 5), zeroZone=(-1, -1), criteria=criteria)
        return refined.reshape(-1, 2)

    def _validate_detection(
        self,
        corners: np.ndarray,
        rvec: np.ndarray,
        tvec: np.ndarray,
    ) -> tuple[bool, str, float]:
        area = _quad_area_px(corners)
        if area < self.min_marker_area_px:
            return False, f"area={area:.0f}px", area

        squareness = _quad_squareness(corners)
        if squareness < self.min_squareness:
            return False, f"square={squareness:.2f}", area

        reproj = _reproj_error_px(corners, self.marker_size, rvec, tvec, self._cam_k, self._cam_d)
        if reproj > self.max_reproj_error_px:
            return False, f"reproj={reproj:.1f}px", area

        tvec = tvec.reshape(3)
        if self._t_prev is not None:
            jump = float(np.linalg.norm(tvec - self._t_prev))
            if jump > self.max_pose_jump_m:
                return False, f"jump={jump*1000:.0f}mm", area
            q = _quat_from_rvec(rvec)
            if self._q_prev is not None:
                ang = _quat_angle_deg(q, self._q_prev)
                if ang > self.max_angle_jump_deg:
                    return False, f"dangle={ang:.0f}deg", area

        return True, f"OK reproj={reproj:.1f}px", area

    def _collect_target_candidates(
        self, corners: list, ids: np.ndarray
    ) -> tuple[list[tuple[np.ndarray, int]], list[int]]:
        matches: list[tuple[np.ndarray, int]] = []
        other_ids: list[int] = []
        for idx in range(len(ids)):
            mid = int(ids[idx][0])
            if mid == self.marker_id:
                matches.append((corners[idx][0].astype(np.float32), idx))
            else:
                other_ids.append(mid)
        return matches, other_ids

    def _on_image(self, msg: Image) -> None:
        if self._cam_k is None or self._cam_d is None:
            return
        try:
            bgr = self._bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
        except CvBridgeError as exc:
            self.get_logger().error(f"cv_bridge error: {exc}", throttle_duration_sec=5.0)
            return

        gray = cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY)
        corners, ids, _rej = self._detector.detectMarkers(bgr)
        vis = bgr.copy()
        accepted = False

        if ids is not None and len(ids) > 0:
            if self.draw_all_detections:
                cv2.aruco.drawDetectedMarkers(vis, corners, ids)

            candidates, other_ids = self._collect_target_candidates(corners, ids)
            if other_ids:
                self.get_logger().warning(
                    f"忽略其它 ArUco ID {other_ids}（目标 id={self.marker_id}）",
                    throttle_duration_sec=3.0,
                )

            best: tuple[np.ndarray, np.ndarray, np.ndarray, str] | None = None
            best_reproj = float("inf")
            last_reason = "no candidate"

            for raw_corners, det_idx in candidates:
                refined = self._refine_corners(gray, raw_corners)
                ok, rvec, tvec = _solve_marker_pnp(
                    refined, self.marker_size, self._cam_k, self._cam_d
                )
                if not ok:
                    continue
                valid, reason, _area = self._validate_detection(refined, rvec, tvec)
                reproj = _reproj_error_px(
                    refined, self.marker_size, rvec, tvec, self._cam_k, self._cam_d
                )
                if valid:
                    if reproj < best_reproj:
                        best_reproj = reproj
                        best = (refined, rvec, tvec, reason)
                else:
                    last_reason = reason
                    if self.publish_rejected_overlay:
                        c = refined.astype(np.int32)
                        cv2.polylines(vis, [c], True, (0, 180, 255), 1)
                        cv2.putText(
                            vis,
                            f"REJECT id={self.marker_id} {reason}",
                            (int(c[0, 0]), max(12, int(c[0, 1]) - 6)),
                            cv2.FONT_HERSHEY_SIMPLEX,
                            0.45,
                            (0, 180, 255),
                            1,
                        )
                    self.get_logger().info(
                        f"误识别已丢弃 id={self.marker_id}: {reason}",
                        throttle_duration_sec=1.0,
                    )

            if best is not None:
                refined, rvec, tvec, reason = best
                accepted = True
                c = refined.astype(np.int32)
                cv2.polylines(vis, [c], True, (0, 255, 0), 2)
                cv2.putText(
                    vis,
                    f"ID {self.marker_id} {reason}",
                    (int(c[0, 0]), max(12, int(c[0, 1]) - 8)),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.55,
                    (0, 255, 0),
                    2,
                )
                cv2.drawFrameAxes(
                    vis, self._cam_k, self._cam_d, rvec, tvec, self.marker_size * 0.6
                )
                self._publish_pose(msg.header.stamp, tvec.flatten(), rvec.flatten())
            elif candidates:
                self.get_logger().warning(
                    f"目标 id={self.marker_id} 检出但未通过校验: {last_reason}",
                    throttle_duration_sec=1.5,
                )
                self._q_prev = None
                self._t_prev = None
            else:
                self.get_logger().warning(
                    f"未检出 id={self.marker_id}（视野内 {[int(x[0]) for x in ids]}）",
                    throttle_duration_sec=2.0,
                )
                self._q_prev = None
                self._t_prev = None

        if not accepted and ids is None:
            self._q_prev = None
            self._t_prev = None

        self._publish_result(vis, msg.header)

    def _publish_result(self, vis: np.ndarray, header) -> None:
        now = time.monotonic()
        if now - self._last_result_pub_mono < 1.0 / self.result_max_fps:
            return
        self._last_result_pub_mono = now

        out_img = vis
        if 0.0 < self.result_scale < 0.999:
            out_img = cv2.resize(
                vis,
                None,
                fx=self.result_scale,
                fy=self.result_scale,
                interpolation=cv2.INTER_AREA,
            )

        try:
            out = self._bridge.cv2_to_imgmsg(out_img, encoding="bgr8")
            out.header = header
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
        q = _quat_from_rvec(rvec)
        q = _quat_continuous(q, self._q_prev)
        self._q_prev = q.copy()
        self._t_prev = np.array(tvec, dtype=np.float64).reshape(3)
        pose.pose.orientation.x = float(q[0])
        pose.pose.orientation.y = float(q[1])
        pose.pose.orientation.z = float(q[2])
        pose.pose.orientation.w = float(q[3])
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
