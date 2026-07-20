#!/usr/bin/env bash
# 鼠标划定抓取 ROI，保存到 config/grasp_params.json（vision.roi）
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source "$SCRIPT_DIR/../config/env.sh"
source "$HOME/miniconda3/etc/profile.d/conda.sh"
conda activate "$EAGLE_CONDA_ENV"

export PYTHONUNBUFFERED=1

echo "cwd: $EAGLE_EMBODIED | env: $EAGLE_CONDA_ENV"
echo "params: $GRASP_PARAMS"
echo "操作: 左键拖拽 ROI | r=清空 | s/Enter=保存退出 | q=不保存退出"
echo ""

exec python "$EAGLE_EMBODIED/tool/roi/draw_grasp_roi.py" --params "$GRASP_PARAMS" "$@"
