#!/usr/bin/env python3
"""Kinect Live 3D + RViz 可视化（base_Link 坐标系，依赖手眼标定 TF）。

TF 链（由 tron_handeye_static_tf 发布，默认 publish_eagle_bridge=false）：
  base_Link → rgb_camera_link（handeye JSON，光学/pinhole 语义）

若 publish_eagle_bridge=true（旧 Eagle 感知栈）才额外发：
  rgb_camera_link → camera_color_optical_frame

需另开终端运行感知节点，例如：
  python run/detect_kinect_live_yolo_3d.py --ros

标定 JSON 默认取 Embodied/calibration/handeye 下最新 *_calibration.json；
也可 launch 参数 calibration_json:=/path/to/xxx_calibration.json
"""

from __future__ import annotations

import glob
import os
from typing import Any

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _default_calibration_json() -> str:
    pattern = os.path.expanduser(
        "~/eagle/Embodied/calibration/handeye/**/*_calibration.json"
    )
    files = sorted(glob.glob(pattern, recursive=True))
    return files[-1] if files else ""


def _load_handeye_static_params(config_path: str, calibration_json: str) -> dict[str, Any]:
    with open(config_path, encoding="utf-8") as f:
        cfg = yaml.safe_load(f) or {}
    section = cfg.get("tron_handeye_static_tf", {})
    params = section.get("ros__parameters", {}) if isinstance(section, dict) else {}
    out = dict(params) if isinstance(params, dict) else {}
    out["calibration_json"] = calibration_json
    # handeye JSON 已是 rgb_camera_link 光学/pinhole 语义；勿强制 REP103 bridge（会多转 90°）
    return out


def _launch_setup(context, *args, **kwargs):
    bringup_share = get_package_share_directory("eagle_bringup")
    viz_share = get_package_share_directory("eagle_viz_pkg")
    handeye_share = get_package_share_directory("tron_handeye_pkg")

    rviz_config = os.path.join(bringup_share, "rviz", "eagle_3d.rviz")
    marker_config = os.path.join(viz_share, "config", "object_pose_marker_base_link.yaml")
    fov_config = os.path.join(viz_share, "config", "camera_fov_marker.yaml")
    handeye_config = os.path.join(handeye_share, "config", "tron_handeye.yaml")

    calib_arg = LaunchConfiguration("calibration_json").perform(context).strip()
    calib_json = calib_arg or _default_calibration_json()
    if not calib_json or not os.path.isfile(calib_json):
        return [
            LogInfo(
                msg=(
                    "[kinect_live_3d_viz] 未找到手眼标定 JSON。"
                    "请先 tron_handeye_calibrate.sh，或传 calibration_json:=/path/to/xxx.json"
                )
            ),
        ]

    calib_json = os.path.abspath(calib_json)
    use_rviz = LaunchConfiguration("use_rviz").perform(context).lower() not in ("0", "false", "no")

    static_params = _load_handeye_static_params(handeye_config, calib_json)
    publish_bridge = bool(static_params.get("publish_eagle_bridge", False))
    fov_camera_frame = (
        str(static_params.get("eagle_optical_frame", "camera_color_optical_frame"))
        if publish_bridge
        else str(static_params.get("camera_frame", "rgb_camera_link"))
    )

    static_tf = Node(
        package="tron_handeye_pkg",
        executable="tron_handeye_static_tf",
        name="tron_handeye_static_tf",
        output="screen",
        parameters=[static_params],
    )

    marker_node = Node(
        package="eagle_viz_pkg",
        executable="object_pose_marker_node",
        name="eagle_object_pose_marker_node",
        output="screen",
        parameters=[marker_config],
    )

    fov_node = Node(
        package="eagle_viz_pkg",
        executable="camera_fov_marker_node",
        name="eagle_camera_fov_marker_node",
        output="screen",
        parameters=[fov_config, {"camera_frame": fov_camera_frame}],
    )

    nodes = [
        LogInfo(msg=f"[kinect_live_3d_viz] calibration_json={calib_json}"),
        LogInfo(msg=f"[kinect_live_3d_viz] publish_eagle_bridge={publish_bridge} fov_frame={fov_camera_frame}"),
        LogInfo(msg="[kinect_live_3d_viz] RViz Fixed Frame=base_Link（手眼 TF，非 world）"),
        static_tf,
        marker_node,
        fov_node,
    ]

    if use_rviz:
        nodes.append(
            Node(
                package="rviz2",
                executable="rviz2",
                name="rviz2",
                output="screen",
                arguments=["-d", rviz_config],
            )
        )

    return nodes


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("use_rviz", default_value="true", description="是否启动 RViz2"),
        DeclareLaunchArgument(
            "calibration_json",
            default_value="",
            description="手眼标定 JSON；空则自动取 calibration/handeye 下最新文件",
        ),
        OpaqueFunction(function=_launch_setup),
    ])
