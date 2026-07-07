#!/usr/bin/env bash
# Eagle ROS2 环境可用性检查（Ubuntu 22.04 + Humble）
set -eo pipefail

PASS=0
FAIL=0
WARN=0

ok()   { echo "  [OK]   $*"; PASS=$((PASS + 1)); }
fail() { echo "  [FAIL] $*"; FAIL=$((FAIL + 1)); }
warn() { echo "  [WARN] $*"; WARN=$((WARN + 1)); }

echo "=== Eagle ROS2 环境检查 ==="
echo

# 1. 系统
if [ -f /etc/os-release ]; then
  . /etc/os-release
  if [[ "$VERSION_ID" == "22.04" ]]; then
    ok "Ubuntu $VERSION_ID"
  else
    warn "Ubuntu $VERSION_ID（推荐 22.04）"
  fi
fi

# 2. ROS2 Humble
if [ -f /opt/ros/humble/setup.bash ]; then
  ok "ROS2 Humble 已安装"
else
  fail "ROS2 Humble 未安装"
fi

# 3. 残留 ROS1
if [ -d /opt/ros/noetic ]; then
  warn "检测到 /opt/ros/noetic（已升级系统建议移除或勿 source）"
else
  ok "无 ROS Noetic 残留目录"
fi

# 4. 编译工具
for cmd in colcon rosdep python3; do
  if command -v "$cmd" >/dev/null 2>&1; then
    ok "$cmd 可用"
  else
    fail "$cmd 不可用"
  fi
done

# 5. ROS 依赖包
set +e
source /opt/ros/humble/setup.bash 2>/dev/null
set -e
for pkg in rviz2 cv_bridge tf2_ros visualization_msgs geometry_msgs; do
  if ros2 pkg prefix "$pkg" >/dev/null 2>&1; then
    ok "ROS 包 $pkg"
  else
    fail "缺少 ROS 包 $pkg"
  fi
done

# 6. Eagle workspace
EAGLE_WS="${EAGLE_ROS_WS:-$HOME/eagle/ros_ws}"
if [ -f "$EAGLE_WS/install/setup.bash" ]; then
  ok "eagle ros_ws 已编译"
  set +e
  source "$EAGLE_WS/install/setup.bash"
  set -e
  for pkg in eagle_interfaces eagle_viz_pkg eagle_bringup; do
    if ros2 pkg prefix "$pkg" >/dev/null 2>&1; then
      ok "包 $pkg"
    else
      fail "包 $pkg 未找到"
    fi
  done
else
  fail "eagle ros_ws 未编译（cd $EAGLE_WS && colcon build --symlink-install）"
fi

# 7. Python / rclpy
if python3 -c "import rclpy" 2>/dev/null; then
  ok "系统 Python rclpy"
else
  fail "系统 Python 无法 import rclpy"
fi

# 8. conda + ROS 联合（run/detect_kinect_live_3d.py --ros）
if command -v conda >/dev/null 2>&1 && conda env list 2>/dev/null | grep -q locateanything; then
  if conda run -n locateanything bash -c "
    source /opt/ros/humble/setup.bash
    source $EAGLE_WS/install/setup.bash 2>/dev/null || true
    python3 -c 'from eagle_interfaces.msg import ObjectPoseArray; print(\"ok\")'
  " 2>/dev/null | grep -q ok; then
    ok "conda locateanything + eagle_interfaces"
  else
    warn "conda locateanything 需先 source setup_eagle_ros.sh 再运行 --ros"
  fi
else
  warn "conda locateanything 环境未找到"
fi

# 9. 环境变量冲突
if [ "${ROS_DISTRO:-}" = "noetic" ]; then
  fail "ROS_DISTRO=noetic（与 Humble 冲突，检查 ~/.bashrc）"
elif [ "${ROS_DISTRO:-}" = "humble" ]; then
  ok "ROS_DISTRO=humble"
fi

if echo "${CMAKE_PREFIX_PATH:-}" | grep -q noetic; then
  warn "CMAKE_PREFIX_PATH 含 noetic 路径"
fi

echo
echo "=== 结果: ${PASS} 通过, ${WARN} 警告, ${FAIL} 失败 ==="
[ "$FAIL" -eq 0 ]
