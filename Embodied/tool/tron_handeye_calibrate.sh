#!/usr/bin/env bash
# TRON2 手眼标定交互采集（结果保存到 eagle/Embodied/calibration/handeye）
set -eo pipefail

EMBODIED="$(cd "$(dirname "$0")/.." && pwd)"
RESULT_DIR="$EMBODIED/calibration/handeye"
MIN_NUM="${MIN_NUM:-12}"

# shellcheck disable=SC1091
source "$(dirname "$0")/_handeye_env.sh"

mkdir -p "$RESULT_DIR"

source "${HOME}/miniconda3/etc/profile.d/conda.sh"
conda activate locateanything

_handeye_source_ros
_handeye_check_deps

echo "结果目录: $RESULT_DIR"
echo "按键: Enter=采样  d=撤销  q=求解保存"
echo "需另开终端运行: bash tool/tron_handeye_bringup.sh"
echo ""

exec ros2 run handeye_calibration handeye_calibration_node --ros-args \
  -p mode:=eye_to_hand \
  -p min_num:="$MIN_NUM" \
  -p robot_topic:=/end_pose \
  -p marker_topic:=/aruco_single/pose \
  -p result_save_path:="$RESULT_DIR" \
  "$@"
