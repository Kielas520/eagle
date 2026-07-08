#!/usr/bin/env python3
"""TRON2 RViz 仿真：robot_state_publisher + IK 控制器 + RViz。"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, TimerAction
from launch.conditions import IfCondition
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

MESH_OLD = "package://robot_description/tron2/DACH_TRON2A/meshes/"
MESH_NEW = "package://tron_description/meshes/"


def _patched_urdf_command(urdf_path: str) -> ParameterValue:
    """启动时修补 mesh 路径（Command 列表项会直接拼接，需自带空格）。"""
    return ParameterValue(
        Command([
            "sed ",
            f"'s|{MESH_OLD}|{MESH_NEW}|g' ",
            urdf_path,
        ]),
        value_type=str,
    )


def generate_launch_description():
    desc_share = get_package_share_directory("tron_description")
    sim_share = get_package_share_directory("tron_sim_pkg")
    urdf_path = os.path.join(desc_share, "urdf", "tron2_sim.urdf")
    rviz_config = os.path.join(sim_share, "rviz", "tron_sim.rviz")

    robot_description = _patched_urdf_command(urdf_path)

    tron_sim_controller = Node(
        package="tron_sim_pkg",
        executable="tron_sim_controller",
        name="tron_sim_controller",
        output="screen",
        parameters=[
            {
                "sim_only": True,
                "motion_enabled": LaunchConfiguration("motion_enabled"),
                "max_joint_step_rad": 0.12,
                "publish_rate_hz": 30.0,
            }
        ],
    )

    robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        name="robot_state_publisher",
        output="screen",
        parameters=[{"robot_description": robot_description, "use_sim_time": False}],
    )

    return LaunchDescription([
        DeclareLaunchArgument("use_rviz", default_value="true"),
        DeclareLaunchArgument("use_joint_gui", default_value="false",
                              description="joint_state_publisher_gui 手动拖关节（调试用）"),
        DeclareLaunchArgument("motion_enabled", default_value="true"),

        # 先启动控制器发布 /joint_states，再启动 robot_state_publisher，减少 TF 启动告警
        tron_sim_controller,
        TimerAction(period=0.3, actions=[robot_state_publisher]),
        Node(
            package="tron_sim_pkg",
            executable="robot_description_server",
            name="robot_description_server",
            output="screen",
        ),
        Node(
            package="joint_state_publisher",
            executable="joint_state_publisher_gui",
            name="joint_state_publisher_gui",
            condition=IfCondition(LaunchConfiguration("use_joint_gui")),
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
