#!/usr/bin/env python3
"""仅启动 TRON2 只读 TCP 发布（/end_pose），用于联调或仿真 joint_states 源。"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("source", default_value="ws"),
        DeclareLaunchArgument("arm", default_value="right"),
        DeclareLaunchArgument("robot_ip", default_value="10.192.1.2"),
        DeclareLaunchArgument("accid", default_value="DACH_TRON2A_130"),
        DeclareLaunchArgument("rate_hz", default_value="10.0"),
        Node(
            package="tron_handeye_pkg",
            executable="tron_tcp_pose_publisher",
            name="tron_tcp_pose_publisher",
            output="screen",
            parameters=[{
                "source": LaunchConfiguration("source"),
                "arm": LaunchConfiguration("arm"),
                "frame_id": "base_Link",
                "topic": "/end_pose",
                "rate_hz": LaunchConfiguration("rate_hz"),
                "robot_ip": LaunchConfiguration("robot_ip"),
                "accid": LaunchConfiguration("accid"),
            }],
        ),
    ])
