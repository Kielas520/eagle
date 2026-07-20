#!/usr/bin/env bash
# 只读读取 G1D 双臂 + Dex3 关节（不发运动指令）
# 对齐 TRON2: Embodied/tool/read_joints.sh
set -euo pipefail

ROOT="$(cd "$(dirname "$0")/../.." && pwd)"
# shellcheck disable=SC1091
source "${ROOT}/env.sh"

echo "cwd: ${ROOT} | 只读关节（臂+Dex3）"
echo "提示: 摆好姿态后可用 --teach 或 --save <name> 写入原子动作 JSON"
echo ""

exec python3 "${ROOT}/tools/teach/read_joints.py" "$@"
