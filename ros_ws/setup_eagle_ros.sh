#!/usr/bin/env bash
# Eagle ROS2 Humble 环境初始化（Ubuntu 22.04）
# 用法: source ~/eagle/ros_ws/setup_eagle_ros.sh

EAGLE_ROS_WS="${EAGLE_ROS_WS:-$HOME/eagle/ros_ws}"

# 清除可能残留的 ROS1 环境变量
unset ROS_DISTRO ROS_VERSION ROS_PYTHON_VERSION AMENT_PREFIX_PATH COLCON_PREFIX_PATH
# 清除 CMAKE_PREFIX_PATH 中的 noetic 残留（Ubuntu 20→22 升级后常见）
if [ -n "${CMAKE_PREFIX_PATH:-}" ]; then
  CMAKE_PREFIX_PATH=$(echo "$CMAKE_PREFIX_PATH" | tr ':' '\n' | grep -v noetic | paste -sd: -)
  export CMAKE_PREFIX_PATH
fi

if [ -f /opt/ros/humble/setup.bash ]; then
  source /opt/ros/humble/setup.bash
else
  echo "[eagle_ros] 错误: 未找到 /opt/ros/humble/setup.bash" >&2
  return 1 2>/dev/null || exit 1
fi

if [ -f "$EAGLE_ROS_WS/install/setup.bash" ]; then
  source "$EAGLE_ROS_WS/install/setup.bash"
else
  echo "[eagle_ros] 警告: 未编译 ros_ws，请先执行: cd $EAGLE_ROS_WS && colcon build --symlink-install" >&2
fi

export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-0}"
echo "[eagle_ros] ROS_DISTRO=$ROS_DISTRO  DOMAIN_ID=$ROS_DOMAIN_ID"
