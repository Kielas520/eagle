"""物体表面 ArUco 朝向估计（优化盒子 long-edge yaw）。

约定：码贴在物体顶面。默认用 marker +X（OpenCV 角点 0→1）在 base XY 的投影作为长边方向；
可用 long_axis / yaw_offset_deg 对齐你实际贴纸方向。
"""

from __future__ import annotations

from dataclasses import dataclass

import cv2
import numpy as np

DICT_MAP = {
    "DICT_4X4_50": cv2.aruco.DICT_4X4_50,
    "DICT_4X4_100": cv2.aruco.DICT_4X4_100,
    "DICT_4X4_250": cv2.aruco.DICT_4X4_250,
    "DICT_4X4_1000": cv2.aruco.DICT_4X4_1000,
    "4X4": cv2.aruco.DICT_4X4_50,
    "DICT_4X4": cv2.aruco.DICT_4X4_50,
}


@dataclass
class ArucoYawEstimate:
    yaw_rad: float
    long_axis_xy: np.ndarray
    short_axis_xy: np.ndarray
    center_cam: np.ndarray
    center_base: np.ndarray | None
    marker_id: int
    corners_px: np.ndarray  # (4, 2)
    rvec: np.ndarray
    tvec: np.ndarray
    method: str = "aruco_pnp"
    yaw_source: str = "aruco_base"


def _dictionary(name: str):
    key = str(name).strip()
    if key not in DICT_MAP:
        raise ValueError(f"不支持的 ArUco 字典: {name}；可选 {list(DICT_MAP)}")
    return cv2.aruco.getPredefinedDictionary(DICT_MAP[key])


def _marker_in_box(corners: np.ndarray, box: dict | None, *, margin: float = 0.05) -> bool:
    if box is None:
        return True
    c = corners.reshape(-1, 2).mean(axis=0)
    x1, y1 = float(box["x1"]), float(box["y1"])
    x2, y2 = float(box["x2"]), float(box["y2"])
    bw, bh = max(1.0, x2 - x1), max(1.0, y2 - y1)
    x1 -= bw * margin
    x2 += bw * margin
    y1 -= bh * margin
    y2 += bh * margin
    return bool(x1 <= c[0] <= x2 and y1 <= c[1] <= y2)


def detect_aruco_yaw(
    frame_bgr: np.ndarray,
    *,
    fx: float,
    fy: float,
    cx: float,
    cy: float,
    R_cam_to_base: np.ndarray | None = None,
    t_cam_to_base: np.ndarray | None = None,
    box: dict | None = None,
    dictionary: str = "DICT_4X4_50",
    marker_id: int = 0,
    marker_size_m: float = 0.025,
    long_axis: str = "x",
    yaw_offset_deg: float = 0.0,
    require_in_box: bool = True,
    dist_coeffs: np.ndarray | None = None,
) -> ArucoYawEstimate | None:
    """在 RGB 上检测指定 ArUco，解 PnP，得到 base 水平长边方向。"""
    if frame_bgr is None or frame_bgr.size == 0:
        return None
    size = float(marker_size_m)
    if size <= 1e-4:
        return None

    dict_try = [str(dictionary).strip()]
    # Dictionary4X4 常见两种；同 id 图案不同，检不到时自动试另一套
    for alt in ("DICT_4X4_50", "DICT_4X4_1000", "DICT_4X4_100", "DICT_4X4_250"):
        if alt not in dict_try:
            dict_try.append(alt)

    last_ids = None
    for dict_name in dict_try:
        try:
            aruco_dict = _dictionary(dict_name)
        except ValueError:
            continue
        params = cv2.aruco.DetectorParameters()
        if hasattr(params, "minMarkerPerimeterRate"):
            params.minMarkerPerimeterRate = 0.02
        detector = cv2.aruco.ArucoDetector(aruco_dict, params)
        corners, ids, _rej = detector.detectMarkers(frame_bgr)
        last_ids = ids
        if ids is None or len(ids) == 0:
            continue

        candidates: list[tuple[float, int, np.ndarray, str]] = []
        for i, mid in enumerate(ids.flatten().tolist()):
            c = corners[i][0].astype(np.float32)
            if int(mid) != int(marker_id):
                continue
            if require_in_box and box is not None and not _marker_in_box(c, box):
                continue
            area = float(cv2.contourArea(c))
            candidates.append((area, int(mid), c, dict_name))

        if not candidates and not require_in_box:
            for i, mid in enumerate(ids.flatten().tolist()):
                if int(mid) != int(marker_id):
                    continue
                c = corners[i][0].astype(np.float32)
                candidates.append(
                    (float(cv2.contourArea(c)), int(mid), c, dict_name)
                )

        if not candidates:
            continue

        candidates.sort(key=lambda x: x[0], reverse=True)
        _area, mid, c, used_dict = candidates[0]
        break
    else:
        return None

    half = size * 0.5
    # 与 handeye opencv_aruco_pose_node 一致的物体点顺序
    obj_pts = np.array(
        [
            [-half, half, 0.0],
            [half, half, 0.0],
            [half, -half, 0.0],
            [-half, -half, 0.0],
        ],
        dtype=np.float64,
    )
    K = np.array(
        [[float(fx), 0.0, float(cx)], [0.0, float(fy), float(cy)], [0.0, 0.0, 1.0]],
        dtype=np.float64,
    )
    D = (
        np.zeros(5, dtype=np.float64)
        if dist_coeffs is None
        else np.asarray(dist_coeffs, dtype=np.float64).reshape(-1)
    )
    ok, rvec, tvec = cv2.solvePnP(
        obj_pts, c.astype(np.float64), K, D, flags=cv2.SOLVEPNP_ITERATIVE
    )
    if not ok:
        return None

    R_cm, _ = cv2.Rodrigues(rvec)
    t_cam = tvec.reshape(3)
    axis_name = str(long_axis).strip().lower()
    if axis_name in ("y", "1", "marker_y"):
        axis_cam = R_cm[:, 1].copy()
    else:
        axis_cam = R_cm[:, 0].copy()  # marker +X

    use_base = R_cam_to_base is not None and t_cam_to_base is not None
    if use_base:
        R_cb = np.asarray(R_cam_to_base, dtype=np.float64)
        t_cb = np.asarray(t_cam_to_base, dtype=np.float64).reshape(3)
        axis_base = R_cb @ axis_cam
        center_base = R_cb @ t_cam + t_cb
        long_xy = np.array([axis_base[0], axis_base[1]], dtype=np.float64)
        yaw_source = "aruco_base"
    else:
        # 无手眼：用图像平面方向（角点）
        if axis_name in ("y", "1", "marker_y"):
            # 角点 1→2 ≈ +Y
            v = c[2] - c[1]
        else:
            v = c[1] - c[0]
        long_xy = np.array([float(v[0]), float(v[1])], dtype=np.float64)
        center_base = None
        yaw_source = "aruco_image"

    n = float(np.linalg.norm(long_xy))
    if n < 1e-9:
        return None
    long_xy /= n
    off = float(yaw_offset_deg) * np.pi / 180.0
    if abs(off) > 1e-9:
        c0, s0 = float(np.cos(off)), float(np.sin(off))
        long_xy = np.array(
            [c0 * long_xy[0] - s0 * long_xy[1], s0 * long_xy[0] + c0 * long_xy[1]],
            dtype=np.float64,
        )
        n = float(np.linalg.norm(long_xy))
        long_xy /= max(n, 1e-12)

    # 与 depth yaw 相同：统一到 long_x>=0（二指爪 180° 周期）
    if long_xy[0] < 0:
        long_xy = -long_xy
    short_xy = np.array([-long_xy[1], long_xy[0]], dtype=np.float64)
    yaw = float(np.arctan2(long_xy[1], long_xy[0]))

    return ArucoYawEstimate(
        yaw_rad=yaw,
        long_axis_xy=long_xy,
        short_axis_xy=short_xy,
        center_cam=t_cam.astype(np.float64),
        center_base=center_base.astype(np.float64) if center_base is not None else None,
        marker_id=mid,
        corners_px=c.astype(np.float64),
        rvec=rvec.reshape(3).astype(np.float64),
        tvec=t_cam.astype(np.float64),
        method=f"aruco_pnp:{used_dict}",
        yaw_source=yaw_source,
    )


def draw_aruco_yaw_overlay(draw, est: ArucoYawEstimate, *, font=None) -> None:
    """绿框=ArUco；青线=角点边示意采用轴。"""
    c = est.corners_px
    for i in range(4):
        a, b = c[i], c[(i + 1) % 4]
        draw.line((a[0], a[1], b[0], b[1]), fill=(0, 255, 80), width=3)
    tip_img = (c[0] + c[1]) * 0.5
    base_img = c.mean(axis=0)
    draw.line(
        (base_img[0], base_img[1], tip_img[0], tip_img[1]),
        fill=(0, 220, 255),
        width=4,
    )
    yaw_deg = float(np.degrees(est.yaw_rad))
    draw.text(
        (float(c[0, 0]), float(max(4, c[0, 1] - 18))),
        f"ArUco id={est.marker_id} yaw={yaw_deg:.1f}° [{est.yaw_source}] {est.method}",
        fill=(0, 255, 80),
        font=font,
    )
