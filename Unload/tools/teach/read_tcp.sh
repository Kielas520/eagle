#!/usr/bin/env bash
# 读取 L_ee/R_ee @ pelvis（默认不发运动；--yes 仅读真机关节）
set -euo pipefail
ROOT="$(cd "$(dirname "$0")/../.." && pwd)"
# shellcheck disable=SC1091
source "${ROOT}/env.sh"
exec python "${ROOT}/tools/teach/read_tcp.py" "$@"
