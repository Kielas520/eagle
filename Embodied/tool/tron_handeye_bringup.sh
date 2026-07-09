#!/usr/bin/env bash
# TRON2 眼在手外标定 bringup（pyk4a + ArUco + 只读 TCP），不发运动指令
set -eo pipefail

EMBODIED="$(cd "$(dirname "$0")/.." && pwd)"
# shellcheck disable=SC1091
source "$(dirname "$0")/_handeye_env.sh"

ROBOT_IP="${ROBOT_IP:-10.192.1.2}"
ACCID="${ACCID:-DACH_TRON2A_130}"
SENSOR_SN="${SENSOR_SN:-000030413612}"
export SENSOR_SN
KINECT_DEVICE_ID="${KINECT_DEVICE_ID:--1}"
export KINECT_DEVICE_ID

export ROBOT_TYPE="${ROBOT_TYPE:-DACH_TRON2A}"
export PYTHONUNBUFFERED=1
export HANDEYE_CONDA_PYTHON="${HANDEYE_CONDA_PYTHON:-$(command -v python3)}"

# pyk4a 在 conda；ros2 launch 解析无需 xacro（已不用 Azure ROS 驱动）
source "${HOME}/miniconda3/etc/profile.d/conda.sh"
conda activate locateanything

_handeye_source_ros
_handeye_check_deps

echo "cwd: $EMBODIED | Kinect=pyk4a (libk4a) | ip=$ROBOT_IP | serial=$SENSOR_SN | device_id=$KINECT_DEVICE_ID"
echo "python: $(command -v python3)"
echo "结果保存: $EMBODIED/calibration/handeye/"
echo "标定采集（另开终端，同样勿手动 conda deactivate 后再 source 错环境）:"
echo "  bash tool/tron_handeye_calibrate.sh"
echo ""

exec ros2 launch tron_handeye_pkg tron_handeye_bringup.launch.py \
  robot_ip:="$ROBOT_IP" \
  accid:="$ACCID" \
  "$@"
