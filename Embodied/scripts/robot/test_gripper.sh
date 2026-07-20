#!/usr/bin/env bash
# TRON2 二指夹爪开合测试（会驱动真实夹爪，默认需交互确认或传 --yes）
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source "$SCRIPT_DIR/../../config/env.sh"

export ROBOT_TYPE="${ROBOT_TYPE:-DACH_TRON2A}"
export PYTHONUNBUFFERED=1


echo "cwd: $EAGLE_ROOT | env: locateanything | ROBOT_TYPE=$ROBOT_TYPE | ip=$ROBOT_IP"
echo "⚠️  夹爪测试会真实运动。示例："
echo "  bash scripts/test_gripper.sh --action open --yes"
echo "  bash scripts/test_gripper.sh --action close --yes"
echo "  bash scripts/test_gripper.sh --action cycle --cycles 2 --hold 2 --yes"
echo ""

exec python "$EAGLE_TOOL/robot/tron_test_gripper_ws.py" \
  --ip "$ROBOT_IP" --accid "$ACCID" "$@"
