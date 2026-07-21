#!/usr/bin/env bash
# 读取 G1D TCP（纯订阅 + FK），默认不发运动；--yes 仅读真机关节
set -euo pipefail
ROOT="$(cd "$(dirname "$0")/../.." && pwd)"
# shellcheck disable=SC1091
source "${ROOT}/env.sh"

echo "cwd: ${ROOT} | 只读 TCP（基座系 xyz）"
echo "提示: 摆好姿态后可用 --teach 或 --save <name> 写入 TCP JSON"
echo ""

exec python3 "${ROOT}/tools/teach/read_tcp.py" "$@"
