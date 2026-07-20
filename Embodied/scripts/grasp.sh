#!/usr/bin/env bash
# Eagle 统一抓取入口：支持 VLM (LocateAnything) 和 YOLO 两种视觉后端。
# 真机须本人加 --yes。
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source "$SCRIPT_DIR/../config/env.sh"
source "$HOME/miniconda3/etc/profile.d/conda.sh"
conda activate "$EAGLE_CONDA_ENV"

export ROBOT_TYPE="${ROBOT_TYPE:-DACH_TRON2A}"
export PYTHONUNBUFFERED=1

BACKEND="${1:-vlm}"
if [[ "$BACKEND" == "--backend" ]]; then
    BACKEND="${2:-vlm}"
    shift 2 || true
fi

echo "cwd: $EAGLE_EMBODIED | env: $EAGLE_CONDA_ENV | backend: $BACKEND"
echo "params: $GRASP_PARAMS"
echo "⚠️  默认 dry-run。真机自行追加 --yes。"
echo "流程: home(双臂) → 抓 → via(右) → drop开爪(右) → via(右) → home(右)；左手锁定"
echo ""
echo "示例:"
echo "  bash scripts/grasp.sh --backend vlm --text 盒子"
echo "  bash scripts/grasp.sh --backend yolo --classes mouse"
echo "  bash scripts/grasp.sh --backend vlm --loop --text 盒子 --use-close-box-yaw --yes"
echo ""

exec python "$EAGLE_EMBODIED/main_grasp.py" --backend "$BACKEND" --params "$GRASP_PARAMS" "$@"
