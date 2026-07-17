#!/usr/bin/env bash
# 鼠标划定抓取 ROI，保存到 tool/grasp_params.json（vision.roi）
set -euo pipefail

EMBODIED="$(cd "$(dirname "$0")/.." && pwd)"
# shellcheck disable=SC1091
source "$HOME/miniconda3/etc/profile.d/conda.sh"
conda activate locateanything

export PYTHONUNBUFFERED=1
PARAMS="${GRASP_PARAMS:-$EMBODIED/tool/grasp_params.json}"

echo "cwd: $EMBODIED | env: locateanything"
echo "params: $PARAMS"
echo "操作: 左键拖拽 ROI | r=清空 | s/Enter=保存退出 | q=不保存退出"
echo ""

exec python "$EMBODIED/tool/draw_grasp_roi.py" --params "$PARAMS" "$@"
