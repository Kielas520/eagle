"""Azure Kinect + ArUco 硬件实现。

对拍照用的 CameraProtocol。
"""
from __future__ import annotations

import sys
from pathlib import Path

import cv2
import numpy as np

# 复用 Embodied 的 pyk4a 封装
_EMB = Path(__file__).resolve().parents[3] / "Embodied"
sys.path.insert(0, str(_EMB / "lib"))
from camera.kinect import open_kinect  # noqa: E402
from pyk4a import CalibrationType  # noqa: E402

DICT_MAP: dict[str, int] = {
    "DICT_4X4_50": cv2.aruco.DICT_4X4_50,
    "DICT_4X4_100": cv2.aruco.DICT_4X4_100,
    "DICT_4X4_250": cv2.aruco.DICT_4X4_250,
    "DICT_4X4_1000": cv2.aruco.DICT_4X4_1000,
    "DICT_5X5_1000": cv2.aruco.DICT_5X5_1000,
}


class CameraIntrinsics:
    """从 pyk4a 标定数据提取内参。"""

    def __init__(self, k4a) -> None:
        calib = k4a.calibration
        color = calib.get_camera_matrix(CalibrationType.COLOR)
        self.fx: float = float(color[0, 0])
        self.fy: float = float(color[1, 1])
        self.cx: float = float(color[0, 2])
        self.cy: float = float(color[1, 2])
        self.K: np.ndarray = color.astype(np.float64)
        # 从固件读取真实畸变系数（rational_polynomial: k1-k6, p1, p2）
        # 对标 tron2 azure_kinect_ros_driver → /rgb/camera_info.d
        d = calib.get_distortion_coefficients(CalibrationType.COLOR)
        self.D: np.ndarray = d.astype(np.float64)


class KinectArucoCamera:
    """pyk4a 取流 + OpenCV ArUco 检测。"""

    def __init__(
        self,
        serial: str = "000008613612",
        marker_id: int = 0,
        marker_size: float = 0.064,
        dictionary: str = "DICT_4X4_1000",
    ) -> None:
        self.serial = serial
        self.marker_id = marker_id
        self.marker_size = marker_size
        self._dict_name = dictionary
        self._k4a = None
        self._detector = None
        self._intrinsics = None
        self._last_vis: np.ndarray | None = None
        self._last_corners: list | None = None
        self._last_ids: np.ndarray | None = None
        self._target_corner: np.ndarray | None = None
        self._show_window: bool = False
        self._win_name: str = "ArUco Calibration"

    # ── CameraProtocol ──────────────────────────────────────────────

    def connect(self) -> None:
        # 1536P 对标 tron2 azure_kinect_ros_driver 标定分辨率
        self._k4a = open_kinect(serial=self.serial, depth=False, fps=5, resolution="1536P")
        self._intrinsics = CameraIntrinsics(self._k4a)

        dict_id = DICT_MAP.get(self._dict_name, cv2.aruco.DICT_4X4_1000)
        aruco_dict = cv2.aruco.getPredefinedDictionary(dict_id)
        self._detector = cv2.aruco.ArucoDetector(aruco_dict, cv2.aruco.DetectorParameters())

    def snapshot(self) -> dict | None:
        if self._k4a is None or self._detector is None:
            return None
        capture = self._k4a.get_capture(timeout=1000)
        if capture is None or capture.color is None:
            return None

        bgr = capture.color[:, :, :3]
        result = self._detect(bgr)
        self._last_vis = self._draw_overlay(bgr, result)
        return result

    def get_visualization(self) -> np.ndarray | None:
        return self._last_vis

    def disconnect(self) -> None:
        if self._k4a is not None:
            try:
                self._k4a.stop()
            except Exception:
                pass
            self._k4a = None

    # ── ArUco 检测（与 tron_aruco_pose_node 逻辑一致）─────────────

    def _detect(self, bgr: np.ndarray) -> dict | None:
        corners, ids, _rej = self._detector.detectMarkers(bgr)
        self._last_corners = corners
        self._last_ids = ids
        self._target_corner = None

        if ids is None or len(ids) == 0:
            return None

        c, detected_id, area = self._select_largest(corners, ids)
        if c is None:
            return None
        self._target_corner = c

        half = self.marker_size * 0.5
        obj_pts = np.array(
            [[-half, half, 0.0], [half, half, 0.0], [half, -half, 0.0], [-half, -half, 0.0]],
            dtype=np.float64,
        )
        K = self._intrinsics.K
        D = self._intrinsics.D

        ok, rvec, tvec = cv2.solvePnP(obj_pts, c, K, D, flags=cv2.SOLVEPNP_ITERATIVE)
        if not ok:
            return None

        rot_m, _ = cv2.Rodrigues(rvec)
        T_cam_marker = np.eye(4, dtype=np.float64)
        T_cam_marker[:3, :3] = rot_m
        T_cam_marker[:3, 3] = tvec.flatten()

        return {
            "T_cam_marker": T_cam_marker,
            "detected_id": int(detected_id),
            "area": float(area),
            "rvec": rvec.flatten().tolist(),
            "tvec": tvec.flatten().tolist(),
        }

    def _select_largest(self, corners: list, ids: np.ndarray) -> tuple[np.ndarray | None, int, float]:
        max_area, max_idx = -1.0, -1
        for idx in range(len(ids)):
            c = corners[idx][0].astype(np.float32)
            area = float(cv2.contourArea(c))
            if area > max_area:
                max_area, max_idx = area, idx
        if max_idx < 0:
            return None, -1, max_area
        return corners[max_idx][0].astype(np.float32), int(ids[max_idx][0]), max_area

    def _draw_overlay(self, bgr: np.ndarray, result: dict | None) -> np.ndarray:
        vis = bgr.copy()
        # 绘制所有检测到的 marker（与 tron_aruco_pose_node 一致）
        if self._last_corners is not None and self._last_ids is not None and len(self._last_ids) > 0:
            cv2.aruco.drawDetectedMarkers(vis, self._last_corners, self._last_ids)

        if result is None:
            cv2.putText(vis, "No marker", (20, 40), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 0, 255), 2)
            return vis

        # 高亮目标 marker（红色边框）
        if self._target_corner is not None:
            cv2.polylines(vis, [self._target_corner.astype(np.int32)], True, (0, 0, 255), 2)

        T = result["T_cam_marker"]
        rvec, _ = cv2.Rodrigues(T[:3, :3])
        tvec = T[:3, 3].reshape(3, 1)
        K, D = self._intrinsics.K, self._intrinsics.D
        cv2.drawFrameAxes(vis, K, D, rvec, tvec, self.marker_size * 0.6)
        cv2.putText(vis, f"ID:{result['detected_id']} Area:{int(result['area'])}",
                    (20, 40), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 255, 0), 2)
        return vis

    # ── cv2 可视化窗口 ───────────────────────────────────────────

    def enable_window(self, name: str = "ArUco Calibration") -> None:
        """开启 cv2 可视化窗口。"""
        cv2.namedWindow(name, cv2.WINDOW_NORMAL)
        cv2.resizeWindow(name, 960, 540)
        self._win_name = name
        self._show_window = True

    def show(self) -> int:
        """刷新 cv2 窗口（每帧调用），返回按键码（255 表示无按键）。"""
        if not self._show_window or self._last_vis is None:
            return 255
        cv2.imshow(self._win_name, self._last_vis)
        return cv2.waitKey(1) & 0xFF

    def close_window(self) -> None:
        """关闭 cv2 窗口。"""
        if self._show_window:
            cv2.destroyWindow(self._win_name)
            self._show_window = False
