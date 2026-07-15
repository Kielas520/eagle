#!/usr/bin/env bash
# 只读读取 TRON2 TCP（request_get_move_pose），不发送运动指令
set -euo pipefail

EMBODIED="$(cd "$(dirname "$0")/.." && pwd)"
# shellcheck disable=SC1091
source "$HOME/miniconda3/etc/profile.d/conda.sh"
conda activate locateanything

export ROBOT_TYPE="${ROBOT_TYPE:-DACH_TRON2A}"
export PYTHONUNBUFFERED=1

ROBOT_IP="${ROBOT_IP:-10.192.1.2}"
ACCID="${ACCID:-DACH_TRON2A_130}"

echo "cwd: $EMBODIED | env: locateanything | ip=$ROBOT_IP | read-only TCP"
echo "示例: bash tool/read_tcp.sh --arm right --save calibration/handeye/tcp_right.json"
echo ""

exec python "$EMBODIED/tool/tron_read_tcp_ws.py" \
  --ip "$ROBOT_IP" --accid "$ACCID" "$@"
