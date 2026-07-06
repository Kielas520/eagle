"""Azure Kinect 深度对齐 + 2D bbox → 相机系 XYZ。"""

from __future__ import annotations

from pyk4a import CalibrationType, PyK4A

from object_pose_algorithm import get_robust_3d_centroid


def get_color_intrinsics(k4a: PyK4A) -> tuple[float, float, float, float]:
    """彩色相机内参 (fx, fy, cx, cy)，与 transformed_depth / 彩色图对齐。"""
    k = k4a.calibration.get_camera_matrix(CalibrationType.COLOR)
    return float(k[0, 0]), float(k[1, 1]), float(k[0, 2]), float(k[1, 2])


def bbox_to_xyz_camera(
    box: dict,
    depth_mm: object,
    fx: float,
    fy: float,
    cx: float,
    cy: float,
    *,
    depth_min: float = 0.1,
    depth_max: float = 5.0,
    roi_shrink: float = 0.4,
    depth_percentile: float = 10.0,
    debug: bool = False,
) -> tuple[float, float, float] | None:
    """2D 框 → 彩色相机系 (X,Y,Z)，单位米。Kinect: +X 右, +Y 下, +Z 前。"""
    if depth_mm is None:
        return None

    cx_box = (float(box["x1"]) + float(box["x2"])) / 2.0
    cy_box = (float(box["y1"]) + float(box["y2"])) / 2.0
    box_w = float(box["x2"]) - float(box["x1"])
    box_h = float(box["y2"]) - float(box["y1"])
    if box_w < 4 or box_h < 4:
        return None

    return get_robust_3d_centroid(
        depth_image=depth_mm,
        encoding="16UC1",
        cx_box=cx_box,
        cy_box=cy_box,
        box_width=box_w,
        box_height=box_h,
        depth_min=depth_min,
        depth_max=depth_max,
        roi_shrink=roi_shrink,
        fx=fx,
        fy=fy,
        cx_cam=cx,
        cy_cam=cy,
        depth_percentile=depth_percentile,
        debug=debug,
    )
