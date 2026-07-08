#!/usr/bin/env bash
# 真机只读关节 → TCP/关节镜像到 RViz 仿真（不发送真机运动指令）
set -eo pipefail

EMBODIED="$(cd "$(dirname "$0")/.." && pwd)"
source "$HOME/miniconda3/etc/profile.d/conda.sh"
conda activate locateanything

export ROBOT_TYPE="${ROBOT_TYPE:-DACH_TRON2A}"
export PYTHONUNBUFFERED=1

ROBOT_IP="${ROBOT_IP:-10.192.1.2}"
ACCID="${ACCID:-DACH_TRON2A_130}"

# ROS2 setup.bash 在 set -u 下会访问未定义变量（如 AMENT_TRACE_SETUP_FILES）
set +u
if [ -f "$HOME/eagle/ros_ws/setup_eagle_ros.sh" ]; then
  # shellcheck disable=SC1091
  source "$HOME/eagle/ros_ws/setup_eagle_ros.sh"
else
  echo "[error] 请先编译并 source ~/eagle/ros_ws/setup_eagle_ros.sh" >&2
  exit 1
fi
set -e

echo "cwd: $EMBODIED | env: locateanything + ROS | ip=$ROBOT_IP | accid=$ACCID"
echo "用法示例:"
echo "  bash tool/mirror_real_to_sim.sh --print-only"
echo "  bash tool/mirror_real_to_sim.sh --mode joints          # 精确镜像（推荐）"
echo "  bash tool/mirror_real_to_sim.sh --mode tcp --duration 2"
echo ""

exec python -m tron_sim_pkg.tron_mirror_real_tcp \
  --ip "$ROBOT_IP" --accid "$ACCID" "$@"
