#!/usr/bin/env bash
# 安装 Eagle ROS2 系统依赖（Ubuntu 22.04 + Humble）
set -euo pipefail

sudo apt update
sudo apt install -y \
  ros-humble-rviz2 \
  ros-humble-rviz-default-plugins \
  ros-humble-cv-bridge \
  ros-humble-tf2-ros \
  ros-humble-tf2-geometry-msgs \
  ros-humble-visualization-msgs \
  ros-humble-robot-state-publisher \
  ros-humble-joint-state-publisher \
  ros-humble-joint-state-publisher-gui \
  ros-humble-xacro \
  python3-scipy \
  python3-yaml \
  ros-humble-image-transport \
  ros-humble-camera-info-manager \
  python3-colcon-common-extensions \
  python3-rosdep

echo "依赖安装完成。接下来:"
echo "  cd ~/eagle/ros_ws && colcon build --symlink-install"
echo "  source ~/eagle/ros_ws/setup_eagle_ros.sh"
