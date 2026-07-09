#!/usr/bin/env python3
"""TRON2 手眼标定 bringup：pyk4a Kinect + ArUco + 只读 TCP（无 azure_kinect_ros_driver）。

Kinect / ArUco 依赖 pyk4a 与 OpenCV>=4.7，须用 conda locateanything 的 Python 启动
（ros2 默认 entry_point 为 /usr/bin/python3，会缺 pyk4a 且 ArucoDetector 不可用）。
"""

import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def _default_conda_python() -> str:
    env = os.environ.get("HANDEYE_CONDA_PYTHON", "").strip()
    if env and os.path.isfile(env):
        return env
    return os.path.expanduser("~/miniconda3/envs/locateanything/bin/python")


def generate_launch_description():
    conda_python = LaunchConfiguration("conda_python")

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
        parameters=[{
            "fps": ParameterValue(LaunchConfiguration("fps"), value_type=int),
            "color_resolution": ParameterValue(LaunchConfiguration("color_resolution"), value_type=str),
            "camera_frame": "rgb_camera_link",
            "image_topic": "/rgb/image_raw",
            "camera_info_topic": "/rgb/camera_info",
        }],
    )

    aruco_node = Node(
        package="handeye_camera",
        executable="opencv_aruco_pose_node",
        name="opencv_aruco_pose_node",
        output="screen",
        prefix=[conda_python],
        parameters=[
            {"marker_id": ParameterValue(LaunchConfiguration("markerId"), value_type=int)},
            {"marker_size": ParameterValue(LaunchConfiguration("markerSize"), value_type=float)},
            {"dictionary": ParameterValue(LaunchConfiguration("dictionary"), value_type=str)},
            {"camera_frame": ParameterValue(LaunchConfiguration("camera_frame"), value_type=str)},
            {"image": ParameterValue(LaunchConfiguration("image"), value_type=str)},
            {"camera_info": ParameterValue(LaunchConfiguration("camera_info"), value_type=str)},
            {"pose_topic": ParameterValue(LaunchConfiguration("pose_topic"), value_type=str)},
            {"result_topic": ParameterValue(LaunchConfiguration("result_topic"), value_type=str)},
        ],
    )

    tcp_node = Node(
        package="tron_handeye_pkg",
        executable="tron_tcp_pose_publisher",
        name="tron_tcp_pose_publisher",
        output="screen",
        parameters=[{
            "source": LaunchConfiguration("tcp_source"),
            "arm": LaunchConfiguration("arm"),
            "frame_id": "base_Link",
            "topic": "/end_pose",
            "rate_hz": LaunchConfiguration("tcp_rate_hz"),
            "robot_ip": LaunchConfiguration("robot_ip"),
            "accid": LaunchConfiguration("accid"),
        }],
    )

    static_tf = Node(
        package="tron_handeye_pkg",
        executable="tron_handeye_static_tf",
        name="tron_handeye_static_tf",
        output="screen",
        condition=IfCondition(LaunchConfiguration("publish_calib_tf")),
        parameters=[{
            "calibration_json": LaunchConfiguration("calibration_json"),
            "parent_frame": "base_Link",
            "camera_frame": "rgb_camera_link",
            "publish_eagle_bridge": LaunchConfiguration("publish_eagle_bridge"),
        }],
    )

    handeye_ws = os.environ.get("HANDEYE_WS", os.path.expanduser("~/handeye_calibration"))
    handeye_install = os.path.join(handeye_ws, "install", "handeye_camera")
    if not os.path.isdir(handeye_install):
        return LaunchDescription([
            LogInfo(msg=(
                "[tron_handeye] 未找到 handeye_camera。请编译 ~/handeye_calibration "
                "并 source install/setup.bash"
            )),
        ])

    return LaunchDescription([
        DeclareLaunchArgument("conda_python", default_value=_default_conda_python()),
        DeclareLaunchArgument("robot_ip", default_value="10.192.1.2"),
        DeclareLaunchArgument("accid", default_value="DACH_TRON2A_130"),
        # Kinect 序列号：环境变量 SENSOR_SN（bringup.sh 导出），勿经 launch 数字参数
        DeclareLaunchArgument("fps", default_value="5"),
        DeclareLaunchArgument("color_resolution", default_value="720P"),
        DeclareLaunchArgument("markerId", default_value="0"),
        DeclareLaunchArgument("markerSize", default_value="0.10"),
        DeclareLaunchArgument("dictionary", default_value="DICT_4X4_1000"),
        DeclareLaunchArgument("camera_frame", default_value="rgb_camera_link"),
        DeclareLaunchArgument("image", default_value="/rgb/image_raw"),
        DeclareLaunchArgument("camera_info", default_value="/rgb/camera_info"),
        DeclareLaunchArgument("pose_topic", default_value="/aruco_single/pose"),
        DeclareLaunchArgument("result_topic", default_value="/aruco_single/result"),
        DeclareLaunchArgument("arm", default_value="right"),
        DeclareLaunchArgument("tcp_source", default_value="ws"),
        DeclareLaunchArgument("tcp_rate_hz", default_value="10.0"),
        DeclareLaunchArgument("publish_calib_tf", default_value="false"),
        DeclareLaunchArgument("calibration_json", default_value=""),
        DeclareLaunchArgument("publish_eagle_bridge", default_value="false"),
        kinect_node,
        aruco_node,
        tcp_node,
        static_tf,
    ])
