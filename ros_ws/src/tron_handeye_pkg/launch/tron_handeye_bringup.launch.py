#!/usr/bin/env python3
"""TRON2 手眼标定 bringup：pyk4a Kinect + ArUco + 只读 TCP。

所有可配置参数见 config/tron_handeye.yaml（默认对齐 ~/handeye_calibration）。
Kinect 序列号仅环境变量 SENSOR_SN；可选 config_file:= 指定其它 yaml。
"""

from __future__ import annotations

import os
from typing import Any

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _default_conda_python() -> str:
    env = os.environ.get("HANDEYE_CONDA_PYTHON", "").strip()
    if env and os.path.isfile(env):
        return env
    return os.path.expanduser("~/miniconda3/envs/locateanything/bin/python")


def _default_config_file() -> str:
    return os.path.join(
        get_package_share_directory("tron_handeye_pkg"), "config", "tron_handeye.yaml"
    )


def _load_yaml(path: str) -> dict[str, Any]:
    with open(path, encoding="utf-8") as f:
        data = yaml.safe_load(f)
    return data if isinstance(data, dict) else {}


def _params(cfg: dict[str, Any], node_name: str) -> dict[str, Any]:
    section = cfg.get(node_name, {})
    if not isinstance(section, dict):
        return {}
    params = section.get("ros__parameters", {})
    return dict(params) if isinstance(params, dict) else {}


def _as_tf_bool(value: Any) -> str:
    return "true" if bool(value) else "false"


def _launch_setup(context, *args, **kwargs):
    config_path = LaunchConfiguration("config_file").perform(context)
    cfg = _load_yaml(config_path)
    bringup = _params(cfg, "tron_handeye_bringup")
    conda_python = LaunchConfiguration("conda_python").perform(context)

    publish_calib = _as_tf_bool(bringup.get("publish_calib_tf", False))
    calib_json = str(bringup.get("calibration_json", "") or "")

    static_params = _params(cfg, "tron_handeye_static_tf")
    static_params["calibration_json"] = calib_json
    static_params["publish_eagle_bridge"] = bool(bringup.get("publish_eagle_bridge", False))

    handeye_ws = os.environ.get("HANDEYE_WS", os.path.expanduser("~/handeye_calibration"))
    handeye_install = os.path.join(handeye_ws, "install", "handeye_calibration")
    if not os.path.isdir(handeye_install):
        return [
            LogInfo(msg=(
                "[tron_handeye] 未找到 handeye_calibration。请编译 ~/handeye_calibration "
                "并 source install/setup.bash"
            )),
        ]

    kinect_node = Node(
        package="tron_handeye_pkg",
        executable="kinect_pyk4a_publisher",
        name="kinect_pyk4a_publisher",
        output="screen",
        prefix=[conda_python],
        additional_env={
            "SENSOR_SN": os.environ.get("SENSOR_SN", "000030413612"),
            "KINECT_DEVICE_ID": os.environ.get("KINECT_DEVICE_ID", "-1"),
        },
        parameters=[_params(cfg, "kinect_pyk4a_publisher")],
    )

    aruco_node = Node(
        package="tron_handeye_pkg",
        executable="tron_aruco_pose_node",
        name="tron_aruco_pose_node",
        output="screen",
        prefix=[conda_python],
        parameters=[_params(cfg, "tron_aruco_pose_node")],
    )

    tcp_node = Node(
        package="tron_handeye_pkg",
        executable="tron_tcp_pose_publisher",
        name="tron_tcp_pose_publisher",
        output="screen",
        parameters=[_params(cfg, "tron_tcp_pose_publisher")],
    )

    static_tf = Node(
        package="tron_handeye_pkg",
        executable="tron_handeye_static_tf",
        name="tron_handeye_static_tf",
        output="screen",
        condition=IfCondition(publish_calib),
        parameters=[static_params],
    )

    return [
        LogInfo(msg=f"[tron_handeye] config={config_path} publish_calib_tf={publish_calib}"),
        kinect_node,
        aruco_node,
        tcp_node,
        static_tf,
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("config_file", default_value=_default_config_file()),
        DeclareLaunchArgument("conda_python", default_value=_default_conda_python()),
        OpaqueFunction(function=_launch_setup),
    ])
