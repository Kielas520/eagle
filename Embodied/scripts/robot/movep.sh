#!/usr/bin/env bash
# TRON2 MoveP（会驱动真实手臂）。默认 dry-run；真机必须显式 --yes。
# 未获许可请勿对真机执行 --yes。任何代理/脚本不得私自发控制指令。
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source "$SCRIPT_DIR/../../config/env.sh"
# shellcheck disable=SC1091

export ROBOT_TYPE="${ROBOT_TYPE:-DACH_TRON2A}"
export PYTHONUNBUFFERED=1


echo "cwd: $EAGLE_ROOT | env: locateanything | ip=$ROBOT_IP"
echo "⚠️  MoveP 会真实运动。默认 dry-run；真机须你本人加 --yes。"
echo "说明: MoveP 一次发左右；另一侧若自然下垂越界，固件会空成功——单臂请加 --hold-rest。"
echo "示例:"
echo "  bash scripts/read_tcp.sh --arm both --save /tmp/tcp_both.json"
echo "  bash scripts/movep.sh --from-json /tmp/tcp_both.json --arm both          # 预览"
echo "  bash scripts/movep.sh --from-json /tmp/tcp_right.json --arm right --hold-rest  # 预览单臂"
echo ""

exec python "$EAGLE_TOOL/robot/tron_movep_ws.py" \
  --ip "$ROBOT_IP" --accid "$ACCID" "$@"
