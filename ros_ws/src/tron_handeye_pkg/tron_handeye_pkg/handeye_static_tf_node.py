#!/usr/bin/env python3
"""从 handeye_calibration JSON 发布 base_Link → rgb_camera_link 静态 TF。

JSON 语义与 handeye_calibration verify 一致：p_base = T @ p_cam。
不在此节点重复 Kinect 光学系转换；camera_frame 默认 rgb_camera_link（handeye_camera）。

可选 publish_eagle_bridge：额外发布 rgb_camera_link → camera_color_optical_frame（REP-103），
供 Eagle 感知栈对接，与 eagle_viz_pkg/camera_static_tf_node 相同约定。
"""

from __future__ import annotations

import json
from pathlib import Path

import rclpy
from geometry_msgs.msg import TransformStamped
from rclpy.node import Node
from tf2_ros import StaticTransformBroadcaster


def _load_T(json_path: str) -> tuple[list[float], list[float]]:
    with open(json_path, encoding="utf-8") as f:
        data = json.load(f)
    pos = data["position"]
    quat = data["orientation"]
    if len(pos) != 3 or len(quat) != 4:
        raise ValueError("JSON 需含 position[3] 与 orientation[x,y,z,w]")
    return pos, quat


class TronHandeyeStaticTfNode(Node):
    def __init__(self) -> None:
        super().__init__("tron_handeye_static_tf")

        self.declare_parameter("parent_frame", "base_Link")
        self.declare_parameter("camera_frame", "rgb_camera_link")
        self.declare_parameter("calibration_json", "")
        self.declare_parameter("publish_eagle_bridge", False)
        self.declare_parameter("eagle_optical_frame", "camera_color_optical_frame")

        parent = str(self.get_parameter("parent_frame").value)
        camera = str(self.get_parameter("camera_frame").value)
        json_path = str(self.get_parameter("calibration_json").value).strip()
        bridge = bool(self.get_parameter("publish_eagle_bridge").value)
        optical = str(self.get_parameter("eagle_optical_frame").value)

        if not json_path:
            raise RuntimeError("请设置 calibration_json 为 handeye_calibration 输出 JSON 路径")

        pos, quat = _load_T(json_path)
        self.get_logger().info(f"加载标定: {json_path}")

        transforms: list[TransformStamped] = []
        stamp = self.get_clock().now().to_msg()

        t_cam = TransformStamped()
        t_cam.header.stamp = stamp
        t_cam.header.frame_id = parent
        t_cam.child_frame_id = camera
        t_cam.transform.translation.x = float(pos[0])
        t_cam.transform.translation.y = float(pos[1])
        t_cam.transform.translation.z = float(pos[2])
        t_cam.transform.rotation.x = float(quat[0])
        t_cam.transform.rotation.y = float(quat[1])
        t_cam.transform.rotation.z = float(quat[2])
        t_cam.transform.rotation.w = float(quat[3])
        transforms.append(t_cam)

        if bridge:
            t_opt = TransformStamped()
            t_opt.header.stamp = stamp
            t_opt.header.frame_id = camera
            t_opt.child_frame_id = optical
            t_opt.transform.rotation.x = -0.5
            t_opt.transform.rotation.y = 0.5
            t_opt.transform.rotation.z = -0.5
            t_opt.transform.rotation.w = 0.5
            transforms.append(t_opt)
            self.get_logger().info(f"Eagle 桥接: {camera} → {optical} (REP-103)")

        self._broadcaster = StaticTransformBroadcaster(self)
        self._broadcaster.sendTransform(transforms)
        self.get_logger().info(f"已发布静态 TF: {parent} → {camera}")


def main() -> None:
    rclpy.init()
    node = TronHandeyeStaticTfNode()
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
