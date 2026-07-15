#!/usr/bin/env bash
# TRON2 MoveP（会驱动真实手臂）。默认 dry-run；真机必须显式 --yes。
# 未获许可请勿对真机执行 --yes。任何代理/脚本不得私自发控制指令。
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
echo "⚠️  MoveP 会真实运动。默认 dry-run；真机须你本人加 --yes。"
echo "说明: MoveP 一次发左右；另一侧若自然下垂越界，固件会空成功——单臂请加 --hold-rest。"
echo "示例:"
echo "  bash tool/read_tcp.sh --arm both --save /tmp/tcp_both.json"
echo "  bash tool/movep.sh --from-json /tmp/tcp_both.json --arm both          # 预览"
echo "  bash tool/movep.sh --from-json /tmp/tcp_right.json --arm right --hold-rest  # 预览单臂"
echo ""

exec python "$EMBODIED/tool/tron_movep_ws.py" \
  --ip "$ROBOT_IP" --accid "$ACCID" "$@"
