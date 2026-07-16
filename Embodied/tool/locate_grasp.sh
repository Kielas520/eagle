#!/usr/bin/env bash
# LocateAnything 抓取：默认读取 tool/grasp_params.json。真机须本人加 --yes。
set -euo pipefail

EMBODIED="$(cd "$(dirname "$0")/.." && pwd)"
# shellcheck disable=SC1091
source "$HOME/miniconda3/etc/profile.d/conda.sh"
conda activate locateanything

export ROBOT_TYPE="${ROBOT_TYPE:-DACH_TRON2A}"
export PYTHONUNBUFFERED=1

PARAMS="${GRASP_PARAMS:-$EMBODIED/tool/grasp_params.json}"

echo "cwd: $EMBODIED | env: locateanything"
echo "params: $PARAMS"
echo "⚠️  默认 dry-run。改参数请编辑 grasp_params.json；真机自行追加 --yes。"
echo "流程: home(双臂) → 抓 → via(右) → drop开爪(右) → via(右) → home(右)；左手锁定"
echo "连续: bash tool/locate_grasp.sh --loop   # 多目标近→远，扫完再扫；Ctrl+C 停"
echo "示例: bash tool/locate_grasp.sh | bash tool/locate_grasp.sh --preview | bash tool/locate_grasp.sh --loop --yes"
echo ""

exec python "$EMBODIED/run/locate_grasp_once.py" --params "$PARAMS" "$@"
