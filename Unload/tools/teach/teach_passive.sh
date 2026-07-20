#!/usr/bin/env bash
# G1D 臂被动示教（可拖动）；保存姿态请另开终端 read_joints.sh --save
set -euo pipefail
ROOT="$(cd "$(dirname "$0")/../.." && pwd)"
# shellcheck disable=SC1091
source "${ROOT}/env.sh"
exec python3 "${ROOT}/tools/teach/teach_passive.py" "$@"
