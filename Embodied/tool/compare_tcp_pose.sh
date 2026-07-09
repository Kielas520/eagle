#!/usr/bin/env bash
# 对比 TRON2 两种 TCP：URDF FK vs SDK request_get_move_pose（只读，不发运动）
set -eo pipefail

EMBODIED="$(cd "$(dirname "$0")/.." && pwd)"
source "$HOME/miniconda3/etc/profile.d/conda.sh"
conda activate locateanything

export ROBOT_TYPE="${ROBOT_TYPE:-DACH_TRON2A}"
export PYTHONUNBUFFERED=1

ROBOT_IP="${ROBOT_IP:-10.192.1.2}"
ACCID="${ACCID:-DACH_TRON2A_130}"

set +u
if [ -f "$HOME/eagle/ros_ws/setup_eagle_ros.sh" ]; then
  # shellcheck disable=SC1091
  source "$HOME/eagle/ros_ws/setup_eagle_ros.sh"
else
  echo "[error] 请先 source ~/eagle/ros_ws/setup_eagle_ros.sh" >&2
  exit 1
fi
set -e

echo "cwd: $EMBODIED | ip=$ROBOT_IP | accid=$ACCID"
echo "对比: joint+URDF FK (grasper_base_*) vs request_get_move_pose (SDK 3.6.6)"
echo ""

exec python -m tron_sim_pkg.tron_compare_tcp_pose \
  --ip "$ROBOT_IP" --accid "$ACCID" "$@"
