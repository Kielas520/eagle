"""Azure Kinect helpers for pyk4a."""

import os

_K4A_LIB = "/usr/lib/x86_64-linux-gnu/libk4a1.4"
if _K4A_LIB not in os.environ.get("LD_LIBRARY_PATH", ""):
    os.environ["LD_LIBRARY_PATH"] = f"{_K4A_LIB}:{os.environ.get('LD_LIBRARY_PATH', '')}"

from pyk4a import Config, ColorResolution, DepthMode, FPS, PyK4A, connected_device_count

DEFAULT_SERIAL = "000008613612"


def find_device_id(expected_serial: str | None) -> int:
    if connected_device_count() == 0:
        raise RuntimeError("No Azure Kinect device found. Check USB 3.0 connection and power.")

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

    raise RuntimeError(f"Serial {expected_serial} not found among connected devices")


_RES_MAP: dict[str, ColorResolution] = {
    "720P": ColorResolution.RES_720P,
    "1080P": ColorResolution.RES_1080P,
    "1440P": ColorResolution.RES_1440P,
    "1536P": ColorResolution.RES_1536P,
}


def open_kinect(
    serial: str | None = DEFAULT_SERIAL,
    device_id: int = -1,
    fps: int = 15,
    depth: bool = False,
    resolution: str = "720P",
) -> PyK4A:
    idx = device_id if device_id >= 0 else find_device_id(serial)
    fps_enum = FPS.FPS_30 if fps == 30 else (FPS.FPS_5 if fps == 5 else FPS.FPS_15)
    res = _RES_MAP.get(resolution.upper(), ColorResolution.RES_720P)
    config = Config(
        color_resolution=res,
        depth_mode=DepthMode.NFOV_UNBINNED if depth else DepthMode.OFF,
        synchronized_images_only=bool(depth),
        camera_fps=fps_enum,
    )
    k4a = PyK4A(config=config, device_id=idx)
    k4a.start()
    return k4a


from __future__ import annotations

from pyk4a import CalibrationType, PyK4A

from lib.camera.pose3d import get_robust_3d_centroid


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
