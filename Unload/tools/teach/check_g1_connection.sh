#!/usr/bin/env bash
# 检查 G1 DDS lowstate 是否可达（只读，不发指令）
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
# shellcheck disable=SC1091
source "${ROOT}/env.sh"

IFACE="${1:-${UNLOAD_NETWORK_INTERFACE:-}}"
export PYTHONPATH="${ROOT}:${PYTHONPATH:-}"

# 先 ping 机器人
ROBOT_IP="${ROBOT_IP:-192.168.123.161}"
echo "[check] ping ${ROBOT_IP}..."
if ping -c 2 -W 2 "${ROBOT_IP}" > /dev/null 2>&1; then
  echo "[check] ping OK"
else
  echo "[check] FAIL ping ${ROBOT_IP} 不通，检查网线/上电" >&2
  exit 1
fi

python3 - <<PY
import os, sys, time
sys.path.insert(0, "${ROOT}")
from src.robot.core.dds import init_dds

iface = os.environ.get("UNLOAD_NETWORK_INTERFACE") or ("${IFACE}" or None)
print(f"[check] iface={iface!r}")
try:
    init_dds(iface if iface else None)
    from unitree_sdk2py.core.channel import ChannelSubscriber
    from unitree_sdk2py.idl.unitree_hg.msg.dds_ import LowState_
    sub = ChannelSubscriber("rt/lowstate", LowState_)
    sub.Init()
    t0 = time.time()
    while time.time() - t0 < 3.0:
        msg = sub.Read()
        if msg is not None:
            q15 = msg.motor_state[15].q
            print(f"OK  rt/lowstate 收到 mode_machine={getattr(msg,'mode_machine', '?')} left_shoulder_pitch={q15:.3f}")
            raise SystemExit(0)
        time.sleep(0.05)
    print("FAIL 3s 内未收到 rt/lowstate（检查网卡/上电/是否被其它进程占用）", file=sys.stderr)
    raise SystemExit(1)
except Exception as e:
    print(f"FAIL {e}", file=sys.stderr)
    raise SystemExit(1)
PY
