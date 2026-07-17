"""Azure Kinect 硬件 — 取流 + 深度投影。

合并自 lib/kinect_utils.py + lib/kinect_depth_utils.py。
"""
from __future__ import annotations

import os

_K4A_LIB = "/usr/lib/x86_64-linux-gnu/libk4a1.4"
if _K4A_LIB not in os.environ.get("LD_LIBRARY_PATH", ""):
    os.environ["LD_LIBRARY_PATH"] = f"{_K4A_LIB}:{os.environ.get('LD_LIBRARY_PATH', '')}"

from pyk4a import CalibrationType, Config, ColorResolution, DepthMode, FPS, PyK4A, connected_device_count

DEFAULT_SERIAL = "000030413612"


# ── 设备管理 ────────────────────────────────────────────────────────

def find_device_id(expected_serial: str | None) -> int:
    if connected_device_count() == 0:
        raise RuntimeError("No Azure Kinect device found")
    if not expected_serial:
        return 0
    for device_id in range(connected_device_count()):
        probe = PyK4A(device_id=device_id)
        probe.open()
        serial = probe.serial
        probe.close()
        if serial == expected_serial:
            return device_id
        print(f"  device {device_id}: serial={serial}")
    raise RuntimeError(f"Serial {expected_serial} not found")


def open_kinect(
    serial: str | None = DEFAULT_SERIAL,
    device_id: int = -1,
    fps: int = 30,
    depth: bool = False,
) -> PyK4A:
    idx = device_id if device_id >= 0 else find_device_id(serial)
    fps_enum = FPS.FPS_30 if fps == 30 else (FPS.FPS_5 if fps == 5 else FPS.FPS_15)
    config = Config(
        color_resolution=ColorResolution.RES_720P,
        depth_mode=DepthMode.NFOV_UNBINNED if depth else DepthMode.OFF,
        synchronized_images_only=bool(depth),
        camera_fps=fps_enum,
    )
    k4a = PyK4A(config=config, device_id=idx)
    k4a.start()
    return k4a


# ── 内参 ────────────────────────────────────────────────────────────

def get_intrinsics(k4a: PyK4A) -> tuple[float, float, float, float]:
    """(fx, fy, cx, cy) — 彩色相机内参。"""
    k = k4a.calibration.get_camera_matrix(CalibrationType.COLOR)
    return float(k[0, 0]), float(k[1, 1]), float(k[0, 2]), float(k[1, 2])


# ── 2D bbox → 相机系 XYZ ────────────────────────────────────────────

def bbox_to_xyz(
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
    """2D 框 → 相机系 (X,Y,Z) 米。+X 右, +Y 下, +Z 前。"""
    from object_pose_algorithm import get_robust_3d_centroid

    if depth_mm is None:
        return None

    cx_box = (float(box["x1"]) + float(box["x2"])) / 2.0
    cy_box = (float(box["y1"]) + float(box["y2"])) / 2.0
    box_w = float(box["x2"]) - float(box["x1"])
    box_h = float(box["y2"]) - float(box["y1"])
    if box_w < 4 or box_h < 4:
        return None

    return get_robust_3d_centroid(
        depth_image=depth_mm, encoding="16UC1",
        cx_box=cx_box, cy_box=cy_box, box_width=box_w, box_height=box_h,
        depth_min=depth_min, depth_max=depth_max, roi_shrink=roi_shrink,
        fx=fx, fy=fy, cx_cam=cx, cy_cam=cy,
        depth_percentile=depth_percentile, debug=debug,
    )
