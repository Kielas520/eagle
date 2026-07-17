#!/usr/bin/env bash
# 只读读取 TRON2 TCP（request_get_move_pose），不发送运动指令
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source "$SCRIPT_DIR/../../config/env.sh"
# shellcheck disable=SC1091

export ROBOT_TYPE="${ROBOT_TYPE:-DACH_TRON2A}"
export PYTHONUNBUFFERED=1


echo "cwd: $EAGLE_ROOT | env: locateanything | ip=$ROBOT_IP | read-only TCP"
echo "示例: bash scripts/read_tcp.sh --arm right --save calib_data/handeye/tcp_right.json"
echo ""

exec python "$EAGLE_TOOL/robot/tron_read_tcp_ws.py" \
  --ip "$ROBOT_IP" --accid "$ACCID" "$@"
