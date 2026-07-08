#!/usr/bin/env python3
"""发送测试用 /tron/arm_cmd（仅仿真）。"""

from __future__ import annotations

import argparse
import math
from pathlib import Path

import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Pose, Quaternion
from rclpy.node import Node

from tron_interfaces.msg import TronArmCmd


def _quat_from_rpy(roll: float, pitch: float, yaw: float) -> Quaternion:
    cr, sr = math.cos(roll * 0.5), math.sin(roll * 0.5)
    cp, sp = math.cos(pitch * 0.5), math.sin(pitch * 0.5)
    cy, sy = math.cos(yaw * 0.5), math.sin(yaw * 0.5)
    q = Quaternion()
    q.w = cr * cp * cy + sr * sp * sy
    q.x = sr * cp * cy - cr * sp * sy
    q.y = cr * sp * cy + sr * cp * sy
    q.z = cr * cp * sy - sr * sp * cy
    return q


def _pose(x: float, y: float, z: float, rpy=(0.0, 0.0, 0.0)) -> Pose:
    p = Pose()
    p.position.x = x
    p.position.y = y
    p.position.z = z
    p.orientation = _quat_from_rpy(*rpy)
    return p


def _load_presets() -> dict:
    cfg_path = Path(get_package_share_directory("tron_sim_pkg")) / "config" / "tron_sim.yaml"
    with open(cfg_path, encoding="utf-8") as f:
        cfg = yaml.safe_load(f) or {}
    presets = {}
    for name, spec in (cfg.get("pose_presets") or {}).items():
        l = spec["left"]
        r = spec["right"]
        presets[name] = {"left": _pose(l[0], l[1], l[2]), "right": _pose(r[0], r[1], r[2])}
    return presets


class TronSendArmCmd(Node):
    def __init__(self, args: argparse.Namespace) -> None:
        super().__init__("tron_send_arm_cmd")
        presets = _load_presets()
        pub = self.create_publisher(TronArmCmd, args.topic, 10)
        msg = TronArmCmd()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "base_Link"
        msg.mode = args.mode
        msg.duration = float(args.duration)

        if args.preset:
            if args.preset not in presets:
                raise SystemExit(f"未知 preset: {args.preset}, 可选 {sorted(presets)}")
            preset = presets[args.preset]
            msg.left_pose = preset["left"]
            msg.right_pose = preset["right"]
            msg.control_left = True
            msg.control_right = True
        else:
            msg.control_left = args.left or (not args.left and not args.right)
            msg.control_right = args.right or (not args.left and not args.right)
            msg.left_pose = _pose(args.lx, args.ly, args.lz)
            msg.right_pose = _pose(args.rx, args.ry, args.rz)

        pub.publish(msg)
        self.get_logger().info(
            f"已发布 {args.topic} preset={args.preset} mode={msg.mode} "
            f"L=({msg.left_pose.position.x:.2f},{msg.left_pose.position.y:.2f},{msg.left_pose.position.z:.2f}) "
            f"R=({msg.right_pose.position.x:.2f},{msg.right_pose.position.y:.2f},{msg.right_pose.position.z:.2f})"
        )


def main() -> None:
    presets = _load_presets()
    parser = argparse.ArgumentParser(description="发布 TRON2 仿真 arm_cmd")
    parser.add_argument("--topic", default="/tron/arm_cmd")
    parser.add_argument("--preset", choices=sorted(presets.keys()), default=None)
    parser.add_argument("--mode", default="goto", choices=["goto", "track", "stop"])
    parser.add_argument("--duration", type=float, default=2.0)
    parser.add_argument("--left", action="store_true", help="仅左臂（非 preset 时）")
    parser.add_argument("--right", action="store_true", help="仅右臂（非 preset 时）")
    parser.add_argument("--lx", type=float, default=0.45)
    parser.add_argument("--ly", type=float, default=0.25)
    parser.add_argument("--lz", type=float, default=-0.20)
    parser.add_argument("--rx", type=float, default=0.45)
    parser.add_argument("--ry", type=float, default=-0.25)
    parser.add_argument("--rz", type=float, default=-0.20)
    args = parser.parse_args()

    rclpy.init()
    node = TronSendArmCmd(args)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
