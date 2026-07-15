#!/usr/bin/env bash
# TRON2 MoveJ（会驱动真实手臂）。默认 dry-run；真机必须加 --yes。
# 未获许可请勿对真机执行 --yes。
set -euo pipefail

EMBODIED="$(cd "$(dirname "$0")/.." && pwd)"
# shellcheck disable=SC1091
source "$HOME/miniconda3/etc/profile.d/conda.sh"
conda activate locateanything

export ROBOT_TYPE="${ROBOT_TYPE:-DACH_TRON2A}"
export PYTHONUNBUFFERED=1

ROBOT_IP="${ROBOT_IP:-10.192.1.2}"
ACCID="${ACCID:-DACH_TRON2A_130}"

echo "cwd: $EMBODIED | env: locateanything | ROBOT_TYPE=$ROBOT_TYPE | ip=$ROBOT_IP"
echo "⚠️  MoveJ 会真实运动手臂。先 dry-run，确认后再加 --yes。"
echo "示例："
echo "  bash tool/movej.sh --preset 20260714 --arm right          # 只打印"
echo "  bash tool/movej.sh --preset 20260714 --arm right --yes    # 真机（需明确许可）"
echo "  bash tool/movej.sh --arm right --joints '-0.3183,-0.0284,0.0038,-0.7413,0.0128,0.0741,-0.1000' --yes"
echo ""

exec python "$EMBODIED/tool/tron_movej_ws.py" \
  --ip "$ROBOT_IP" --accid "$ACCID" "$@"
