#!/usr/bin/env python3
"""Kinect Live 3D + RViz 可视化 launch（world 坐标系，地面 z=0）。"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    bringup_share = get_package_share_directory("eagle_bringup")
    viz_share = get_package_share_directory("eagle_viz_pkg")
    rviz_config = os.path.join(bringup_share, "rviz", "eagle_3d.rviz")
    marker_config = os.path.join(viz_share, "config", "object_pose_marker.yaml")

    return LaunchDescription([
        DeclareLaunchArgument("use_rviz", default_value="true", description="是否启动 RViz2"),

        # camera_height_m 等参数统一从 object_pose_marker.yaml 读取
        Node(
            package="eagle_viz_pkg",
            executable="world_frame_node",
            name="eagle_world_frame",
            output="screen",
            parameters=[marker_config],
        ),
        Node(
            package="eagle_viz_pkg",
            executable="object_pose_marker_node",
            name="eagle_object_pose_marker_node",
            output="screen",
            parameters=[marker_config],
        ),
        Node(
            package="rviz2",
            executable="rviz2",
            name="rviz2",
            output="screen",
            arguments=["-d", rviz_config],
            condition=IfCondition(LaunchConfiguration("use_rviz")),
        ),
    ])
