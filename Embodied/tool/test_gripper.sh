#!/usr/bin/env bash
# TRON2 二指夹爪开合测试（会驱动真实夹爪，默认需交互确认或传 --yes）
set -euo pipefail

EMBODIED="$(cd "$(dirname "$0")/.." && pwd)"
source "$HOME/miniconda3/etc/profile.d/conda.sh"
conda activate locateanything

export ROBOT_TYPE="${ROBOT_TYPE:-DACH_TRON2A}"
export PYTHONUNBUFFERED=1

ROBOT_IP="${ROBOT_IP:-10.192.1.2}"
ACCID="${ACCID:-DACH_TRON2A_130}"

echo "cwd: $EMBODIED | env: locateanything | ROBOT_TYPE=$ROBOT_TYPE | ip=$ROBOT_IP"
echo "⚠️  夹爪测试会真实运动。示例："
echo "  bash tool/test_gripper.sh --action open --yes"
echo "  bash tool/test_gripper.sh --action close --yes"
echo "  bash tool/test_gripper.sh --action cycle --cycles 2 --hold 2 --yes"
echo ""

exec python "$EMBODIED/tool/tron_test_gripper_ws.py" \
  --ip "$ROBOT_IP" --accid "$ACCID" "$@"
