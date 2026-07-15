#!/usr/bin/env bash
# YOLO 3D → 手眼 → 右臂 MoveP 一次抓取。默认 dry-run，不发控制指令。
# 真机须你本人显式追加 --yes（任何代理不得代发）。
set -euo pipefail

EMBODIED="$(cd "$(dirname "$0")/.." && pwd)"
# shellcheck disable=SC1091
source "$HOME/miniconda3/etc/profile.d/conda.sh"
conda activate locateanything

export ROBOT_TYPE="${ROBOT_TYPE:-DACH_TRON2A}"
export PYTHONUNBUFFERED=1

ROBOT_IP="${ROBOT_IP:-10.192.1.2}"
ACCID="${ACCID:-DACH_TRON2A_130}"

echo "cwd: $EMBODIED | env: locateanything | ip=$ROBOT_IP"
echo "⚠️  默认 dry-run。真机请你自己在确认后追加 --yes。"
echo "示例:"
echo "  bash tool/yolo_grasp.sh --preview          # 只看识别窗口，不动臂"
echo "  bash tool/yolo_grasp.sh"
echo "  bash tool/yolo_grasp.sh --mock-xyz-base 0.54,-0.31,-0.35"
echo "  bash tool/yolo_grasp.sh --yes   # 仅人工确认后使用"
echo ""

# 若环境里已有 Kinect ROS 驱动占 USB，视觉会失败；请先停驱动再跑本脚本（本脚本用 pyk4a）。
exec python "$EMBODIED/run/yolo_grasp_once.py" \
  --ip "$ROBOT_IP" --accid "$ACCID" "$@"
