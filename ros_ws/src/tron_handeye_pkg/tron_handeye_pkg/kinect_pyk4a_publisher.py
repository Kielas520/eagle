#!/usr/bin/env python3
"""Azure Kinect 彩色流发布（pyk4a / libk4a，无 ROS 驱动）。

发布话题与 handeye_camera ArUco 节点兼容：
  /rgb/image_raw   (bgr8)
  /rgb/camera_info (frame_id=rgb_camera_link)

需在 conda locateanything 环境运行（含 pyk4a）。
"""

from __future__ import annotations

import os
import sys

# libk4a 动态库路径（与 Embodied/lib/kinect_utils.py 一致）
_K4A_LIB = "/usr/lib/x86_64-linux-gnu/libk4a1.4"
if _K4A_LIB not in os.environ.get("LD_LIBRARY_PATH", ""):
    os.environ["LD_LIBRARY_PATH"] = f"{_K4A_LIB}:{os.environ.get('LD_LIBRARY_PATH', '')}"

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from pyk4a import CalibrationType, ColorResolution, Config, DepthMode, FPS, PyK4A, connected_device_count
from rclpy.node import Node
from sensor_msgs.msg import CameraInfo, Image


def _list_device_serials() -> list[tuple[int, str]]:
    found: list[tuple[int, str]] = []
    for device_id in range(connected_device_count()):
        probe = PyK4A(device_id=device_id)
        probe.open()
        found.append((device_id, probe.serial))
        probe.close()
    return found


def _find_device_id(expected_serial: str | None, device_index: int = -1) -> int:
    if connected_device_count() == 0:
        raise RuntimeError("未检测到 Kinect，请检查 USB3 与供电")

    if device_index >= 0:
        if device_index >= connected_device_count():
            raise RuntimeError(
                f"KINECT_DEVICE_ID={device_index} 超出范围，当前共 {connected_device_count()} 台设备"
            )
        return device_index

    if not expected_serial:
        return 0

    for device_id, serial in _list_device_serials():
        if serial == expected_serial:
            return device_id

    lines = "\n".join(f"  device {i}: serial={s}" for i, s in _list_device_serials())
    raise RuntimeError(
        f"未找到序列号 {expected_serial}。已连接设备：\n{lines}\n"
        f"请设置: SENSOR_SN=<上表 serial> bash tool/tron_handeye_bringup.sh"
    )


def _open_kinect(serial: str, fps: int, resolution: str, device_index: int = -1) -> PyK4A:
    res_map = {
        "720P": ColorResolution.RES_720P,
        "1080P": ColorResolution.RES_1080P,
        "1440P": ColorResolution.RES_1440P,
        "1536P": ColorResolution.RES_1536P,
    }
    fps_enum = {5: FPS.FPS_5, 15: FPS.FPS_15, 30: FPS.FPS_30}.get(fps, FPS.FPS_5)
    device_id = _find_device_id(serial or None, device_index)
    cfg = Config(
        color_resolution=res_map.get(resolution.upper(), ColorResolution.RES_720P),
        depth_mode=DepthMode.OFF,
        synchronized_images_only=False,
        camera_fps=fps_enum,
    )
    k4a = PyK4A(config=cfg, device_id=device_id)
    k4a.start()
    return k4a


def _apply_color_controls(
    k4a: PyK4A,
    *,
    exposure_auto: bool,
    exposure_us: int,
    gain: int,
    whitebalance_auto: bool,
    whitebalance_k: int,
    logger,
) -> None:
    """启动后设置彩色相机曝光，减轻近距反光/过曝导致 ArUco 丢检。"""
    try:
        k4a.whitebalance_mode_auto = whitebalance_auto
        if not whitebalance_auto:
            k4a.whitebalance = int(whitebalance_k // 10 * 10)

        k4a.exposure_mode_auto = exposure_auto
        if not exposure_auto:
            k4a.exposure = int(exposure_us)
            k4a.gain = int(gain)

        mode = "auto" if exposure_auto else f"manual exp={exposure_us}us gain={gain}"
        logger.info(f"Kinect 彩色曝光: {mode}")
    except Exception as exc:
        logger.warning(f"Kinect 彩色曝光设置失败（继续 auto）: {exc}")


def _intrinsics(k4a: PyK4A) -> tuple[np.ndarray, np.ndarray, int, int]:
    k = np.array(k4a.calibration.get_camera_matrix(CalibrationType.COLOR), dtype=np.float64)
    d = np.array(k4a.calibration.get_distortion_coefficients(CalibrationType.COLOR), dtype=np.float64)
    # pyk4a 无直接 width/height API，从首帧取
    capture = k4a.get_capture()
    if capture.color is None:
        raise RuntimeError("Kinect 无彩色帧")
    h, w = capture.color.shape[:2]
    return k, d, w, h


class KinectPyk4aPublisher(Node):
    def __init__(self) -> None:
        super().__init__("kinect_pyk4a_publisher")

        # 序列号含前导零，读 SENSOR_SN（与 Embodied/lib/kinect_utils.py DEFAULT_SERIAL 一致）
        serial = os.environ.get("SENSOR_SN", "000030413612").strip() or "000030413612"
        device_index = int(os.environ.get("KINECT_DEVICE_ID", "-1"))

        self.declare_parameter("fps", 5)
        self.declare_parameter("color_resolution", "720P")
        self.declare_parameter("camera_frame", "rgb_camera_link")
        self.declare_parameter("image_topic", "/rgb/image_raw")
        self.declare_parameter("camera_info_topic", "/rgb/camera_info")
        self.declare_parameter("color_exposure_auto", True)
        self.declare_parameter("color_exposure_us", 2500)
        self.declare_parameter("color_gain", 128)
        self.declare_parameter("color_whitebalance_auto", True)
        self.declare_parameter("color_whitebalance_k", 4500)

        fps = int(self.get_parameter("fps").value)
        resolution = str(self.get_parameter("color_resolution").value)
        self._frame_id = str(self.get_parameter("camera_frame").value)
        image_topic = str(self.get_parameter("image_topic").value)
        info_topic = str(self.get_parameter("camera_info_topic").value)
        exposure_auto = bool(self.get_parameter("color_exposure_auto").value)
        exposure_us = int(self.get_parameter("color_exposure_us").value)
        color_gain = int(self.get_parameter("color_gain").value)
        wb_auto = bool(self.get_parameter("color_whitebalance_auto").value)
        wb_k = int(self.get_parameter("color_whitebalance_k").value)

        self.get_logger().info(f"打开 Kinect pyk4a serial={serial} fps={fps} res={resolution}")
        self._k4a = _open_kinect(serial, fps, resolution, device_index)
        _apply_color_controls(
            self._k4a,
            exposure_auto=exposure_auto,
            exposure_us=exposure_us,
            gain=color_gain,
            whitebalance_auto=wb_auto,
            whitebalance_k=wb_k,
            logger=self.get_logger(),
        )
        k, d, w, h = _intrinsics(self._k4a)
        self._bridge = CvBridge()
        self._info = CameraInfo()
        self._info.header.frame_id = self._frame_id
        self._info.width = w
        self._info.height = h
        self._info.distortion_model = "plumb_bob"
        self._info.k = [
            float(k[0, 0]), 0.0, float(k[0, 2]),
            0.0, float(k[1, 1]), float(k[1, 2]),
            0.0, 0.0, 1.0,
        ]
        self._info.d = [float(x) for x in d.flat[:5]]
        self._info.p = [
            float(k[0, 0]), 0.0, float(k[0, 2]), 0.0,
            0.0, float(k[1, 1]), float(k[1, 2]), 0.0,
            0.0, 0.0, 1.0, 0.0,
        ]

        self._img_pub = self.create_publisher(Image, image_topic, 10)
        self._info_pub = self.create_publisher(CameraInfo, info_topic, 10)
        period = 1.0 / max(fps, 1)
        self.create_timer(period, self._on_timer)
        self.get_logger().info(
            f"发布 {image_topic} + {info_topic} frame={self._frame_id} "
            f"fx={k[0,0]:.1f} fy={k[1,1]:.1f} {w}x{h}"
        )

    def _on_timer(self) -> None:
        capture = self._k4a.get_capture()
        if capture is None or capture.color is None:
            return
        # pyk4a 彩色为 BGRA
        bgr = cv2.cvtColor(capture.color, cv2.COLOR_BGRA2BGR)
        stamp = self.get_clock().now().to_msg()
        img_msg = self._bridge.cv2_to_imgmsg(bgr, encoding="bgr8")
        img_msg.header.stamp = stamp
        img_msg.header.frame_id = self._frame_id
        info = CameraInfo()
        info.header.stamp = stamp
        info.header.frame_id = self._frame_id
        info.width = self._info.width
        info.height = self._info.height
        info.distortion_model = self._info.distortion_model
        info.d = list(self._info.d)
        info.k = list(self._info.k)
        info.p = list(self._info.p)
        self._img_pub.publish(img_msg)
        self._info_pub.publish(info)

    def destroy_node(self) -> None:
        try:
            self._k4a.stop()
            self._k4a.close()
        except Exception:
            pass
        super().destroy_node()


def main() -> None:
    try:
        import pyk4a  # noqa: F401
    except ImportError:
        print(
            "[error] 未安装 pyk4a。请: conda activate locateanything",
            file=sys.stderr,
        )
        sys.exit(1)

    rclpy.init()
    node = KinectPyk4aPublisher()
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
