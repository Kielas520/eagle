"""Azure Kinect helpers for pyk4a."""

import os

_K4A_LIB = "/usr/lib/x86_64-linux-gnu/libk4a1.4"
if _K4A_LIB not in os.environ.get("LD_LIBRARY_PATH", ""):
    os.environ["LD_LIBRARY_PATH"] = f"{_K4A_LIB}:{os.environ.get('LD_LIBRARY_PATH', '')}"

from pyk4a import Config, ColorResolution, DepthMode, FPS, PyK4A, connected_device_count

DEFAULT_SERIAL = "000030413612"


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


def open_kinect(
    serial: str | None = DEFAULT_SERIAL,
    device_id: int = -1,
    fps: int = 15,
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
