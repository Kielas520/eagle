#!/usr/bin/env bash
# TRON2 眼在手外标定 bringup（Azure Kinect ROS 驱动 + handeye ArUco + 只读 TCP）
set -eo pipefail

EMBODIED="$(cd "$(dirname "$0")/.." && pwd)"
# shellcheck disable=SC1091
source "$(dirname "$0")/_handeye_env.sh"

SENSOR_SN="${SENSOR_SN:-000030413612}"
export SENSOR_SN

export ROBOT_TYPE="${ROBOT_TYPE:-DACH_TRON2A}"
export PYTHONUNBUFFERED=1
export HANDEYE_CONDA_PYTHON="${HANDEYE_CONDA_PYTHON:-${HOME}/miniconda3/envs/locateanything/bin/python}"

_handeye_source_ros
_handeye_check_deps

CONFIG="$(_handeye_config_file)"

echo "cwd: $EMBODIED | Kinect=azure_kinect_ros_driver | serial=$SENSOR_SN"
echo "config: $CONFIG"
echo "ArUco python: $HANDEYE_CONDA_PYTHON"
echo "参数修改: 编辑 config/tron_handeye.yaml 或 TRON_HANDEYE_CONFIG=..."
echo "结果保存: $EMBODIED/calibration/handeye/"
echo "标定采集（另开终端）: bash tool/tron_handeye_calibrate.sh"
echo ""

exec ros2 launch tron_handeye_pkg tron_handeye_bringup.launch.py \
  config_file:="$CONFIG" \
  conda_python:="$HANDEYE_CONDA_PYTHON" \
  "$@"
