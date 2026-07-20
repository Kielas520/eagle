#!/usr/bin/env bash
# 只读读取 TRON2 关节角（需连接机器人热点，不发送运动指令）
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source "$SCRIPT_DIR/../../config/env.sh"

export ROBOT_TYPE="${ROBOT_TYPE:-DACH_TRON2A}"
export PYTHONUNBUFFERED=1


echo "cwd: $EAGLE_ROOT | env: locateanything | ROBOT_TYPE=$ROBOT_TYPE | ip=$ROBOT_IP"
echo "mode: ${1:-ws} (ws=上层WebSocket推荐, sdk=底层subscribe)"

case "${1:-ws}" in
  ws)
    exec python "$EAGLE_TOOL/robot/tron_read_joint_state_ws.py" --ip "$ROBOT_IP" --accid "$ACCID" "${@:2}"
    ;;
  sdk)
    exec python "$EAGLE_TOOL/robot/tron_read_joint_state.py" --ip "$ROBOT_IP" "${@:2}"
    ;;
  *)
    echo "用法: bash scripts/read_joints.sh [ws|sdk] [额外参数...]"
    exit 1
    ;;
esac
