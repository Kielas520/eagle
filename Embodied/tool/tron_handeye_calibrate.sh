#!/usr/bin/env bash
# TRON2 手眼标定交互采集（结果保存到 eagle/Embodied/calibration/handeye）
set -eo pipefail

EMBODIED="$(cd "$(dirname "$0")/.." && pwd)"
RESULT_DIR="$EMBODIED/calibration/handeye"

# shellcheck disable=SC1091
source "$(dirname "$0")/_handeye_env.sh"

mkdir -p "$RESULT_DIR"

source "${HOME}/miniconda3/etc/profile.d/conda.sh"
conda activate locateanything

_handeye_source_ros
_handeye_check_deps

CONFIG="$(_handeye_config_file)"

echo "config: $CONFIG"
echo "结果目录: $RESULT_DIR"
echo "按键: Enter=采样（合并 echo /end_pose + /aruco_single/pose）  d=撤销  q=求解保存"
echo "需另开终端运行: bash tool/tron_handeye_bringup.sh"
echo ""

exec ros2 run tron_handeye_pkg tron_handeye_calibration_node --ros-args \
  --params-file "$CONFIG" \
  -r __node:=handeye_calibration \
  -p result_save_path:="$RESULT_DIR" \
  "$@"
