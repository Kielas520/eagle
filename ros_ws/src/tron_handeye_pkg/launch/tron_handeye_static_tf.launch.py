#!/usr/bin/env python3
"""发布标定 JSON 对应的 base_Link → rgb_camera_link 静态 TF。"""

from __future__ import annotations

import os
from typing import Any

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _default_config_file() -> str:
    return os.path.join(
        get_package_share_directory("tron_handeye_pkg"), "config", "tron_handeye.yaml"
    )


def _params(cfg: dict[str, Any], node_name: str) -> dict[str, Any]:
    section = cfg.get(node_name, {})
    params = section.get("ros__parameters", {}) if isinstance(section, dict) else {}
    return dict(params) if isinstance(params, dict) else {}


def _launch_setup(context, *args, **kwargs):
    config_path = LaunchConfiguration("config_file").perform(context)
    with open(config_path, encoding="utf-8") as f:
        cfg = yaml.safe_load(f) or {}

    params = _params(cfg, "tron_handeye_static_tf")
    params["calibration_json"] = LaunchConfiguration("calibration_json").perform(context)

    bridge = LaunchConfiguration("publish_eagle_bridge").perform(context).lower()
    if bridge in ("1", "true", "yes"):
        params["publish_eagle_bridge"] = True
    elif bridge in ("0", "false", "no"):
        params["publish_eagle_bridge"] = False

    return [
        Node(
            package="tron_handeye_pkg",
            executable="tron_handeye_static_tf",
            name="tron_handeye_static_tf",
            output="screen",
            parameters=[params],
        ),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("config_file", default_value=_default_config_file()),
        DeclareLaunchArgument("calibration_json", description="handeye_calibration 输出 JSON"),
        DeclareLaunchArgument("publish_eagle_bridge", default_value=""),
        OpaqueFunction(function=_launch_setup),
    ])
