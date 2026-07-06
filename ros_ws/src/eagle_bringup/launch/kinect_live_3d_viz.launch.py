"""Kinect Live 3D + RViz 可视化 launch（参考 Magpie bringup）。"""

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
        DeclareLaunchArgument("fixed_frame", default_value="camera_color_optical_frame",
                              description="RViz Fixed Frame"),

        Node(
            package="eagle_viz_pkg",
            executable="camera_static_tf_node",
            name="eagle_camera_static_tf",
            output="screen",
            parameters=[{
                "parent_frame": "camera_link",
                "child_frame": "camera_color_optical_frame",
            }],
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
