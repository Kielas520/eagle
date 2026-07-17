#!/usr/bin/env bash
# Eagle 项目统一环境配置
# 用法: source config/env.sh
# 所有 Shell 脚本和 Python 脚本都从这里读取路径

set -a  # 自动导出所有变量

# ── 项目根目录 ──
export EAGLE_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
export EAGLE_EMBODIED="$EAGLE_ROOT/Embodied"

# ── 外部模型（gitignored） ──
export EAGLE_MODELS="$EAGLE_ROOT/eagle_models"
export LA_MODEL_PATH="${LA_MODEL_PATH:-$EAGLE_MODELS/LocateAnything-3B}"
export YOLO_MODEL_DIR="${YOLO_MODEL_DIR:-$EAGLE_MODELS/yolo}"
export OSTRACK_DIR="${OSTRACK_DIR:-$EAGLE_MODELS/ostrack}"

# ── 机器人连接 ──
export ROBOT_IP="${ROBOT_IP:-10.192.1.2}"
export ACCID="${ACCID:-DACH_TRON2A_130}"

# ── Kinect ──
export KINECT_SERIAL="${KINECT_SERIAL:-000030413612}"

# ── Conda ──
export EAGLE_CONDA_ENV="${EAGLE_CONDA_ENV:-locateanything}"
export EAGLE_CONDA_PYTHON="${EAGLE_CONDA_PYTHON:-$HOME/miniconda3/envs/$EAGLE_CONDA_ENV/bin/python}"

# ── ROS ──
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-0}"
export HANDEYE_WS="${HANDEYE_WS:-$HOME/handeye_calibration}"
export AZURE_KINECT_WS="${AZURE_KINECT_WS:-$HOME/Azure_Kinect_ROS_Driver}"

# ── 项目路径 ──
export EAGLE_CONFIG="$EAGLE_EMBODIED/config"
export EAGLE_LIB="$EAGLE_EMBODIED/lib"
export EAGLE_RUN="$EAGLE_EMBODIED/run"
export EAGLE_TOOL="$EAGLE_EMBODIED/tool"
export EAGLE_SCRIPTS="$EAGLE_EMBODIED/scripts"
export EAGLE_CALIB_DATA="$EAGLE_EMBODIED/calib_data"
export EAGLE_DATASETS="$EAGLE_EMBODIED/datasets"

# ── 校准参数 ──
export GRASP_PARAMS="${GRASP_PARAMS:-$EAGLE_CONFIG/grasp_params.json}"
export HOME_JSON="${HOME_JSON:-$EAGLE_CONFIG/home.json}"

set +a

echo "[eagle] config/env.sh loaded"
echo "  EAGLE_ROOT=$EAGLE_ROOT"
echo "  EAGLE_MODELS=$EAGLE_MODELS"
