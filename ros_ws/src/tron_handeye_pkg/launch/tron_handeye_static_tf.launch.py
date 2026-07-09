#!/usr/bin/env python3
"""发布标定 JSON 对应的 base_Link → rgb_camera_link 静态 TF。"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("calibration_json", description="handeye_calibration 输出 JSON"),
        DeclareLaunchArgument("publish_eagle_bridge", default_value="false"),
        Node(
            package="tron_handeye_pkg",
            executable="tron_handeye_static_tf",
            name="tron_handeye_static_tf",
            output="screen",
            parameters=[{
                "calibration_json": LaunchConfiguration("calibration_json"),
                "parent_frame": "base_Link",
                "camera_frame": "rgb_camera_link",
                "publish_eagle_bridge": LaunchConfiguration("publish_eagle_bridge"),
            }],
        ),
    ])
