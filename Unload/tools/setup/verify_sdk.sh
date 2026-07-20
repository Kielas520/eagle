#!/usr/bin/env bash
# 验证 Unload SDK 安装
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
# shellcheck disable=SC1091
source "${ROOT}/env.sh"

echo "=== CycloneDDS ==="
if [[ -f "${CYCLONEDDS_HOME}/lib/libddsc.so" ]]; then
  echo "OK  libddsc: ${CYCLONEDDS_HOME}/lib/libddsc.so"
else
  echo "FAIL 未找到 libddsc.so" >&2
  exit 1
fi

echo "=== Python 包 ==="
python3 - <<'PY'
import sys
errors = []

try:
    import cyclonedds
    print(f"OK  cyclonedds {getattr(cyclonedds, '__version__', '?')}")
except Exception as e:
    errors.append(f"FAIL cyclonedds: {e}")

try:
    import unitree_sdk2py
    print(f"OK  unitree_sdk2py")
except Exception as e:
    errors.append(f"FAIL unitree_sdk2py: {e}")

try:
    import pinocchio as pin
    import casadi
    print(f"OK  pinocchio {pin.__version__} + casadi (IK 就绪)")
except Exception as e:
    env = os.environ.get("UNLOAD_CONDA_ENV", "lerobot")
    print(f"WARN pinocchio/casadi 未就绪（仿真/MoveP 需要）: {e}")
    print(f"      请: conda activate {env}")
    print("      或: INSTALL_SIM=1 bash tools/setup/setup_sdk.sh")

try:
    import mujoco
    print(f"OK  mujoco {mujoco.__version__}")
except Exception:
    print("INFO mujoco 未安装（可选，MuJoCo 仿真）")

if errors:
    for e in errors:
        print(e, file=sys.stderr)
    sys.exit(1)
PY

echo "=== 参考控制器路径 ==="
DC="${DATA_COLLECTION_ROOT}"
for p in \
  "${DC}/third_party/xr_teleoperate/teleop/robot_control/robot_arm.py" \
  "${DC}/third_party/xr_teleoperate/teleop/robot_control/robot_arm_ik.py" \
  "${DC}/third_party/unitree_sdk2_python/unitree_sdk2py"
do
  if [[ -e "$p" ]]; then
    echo "OK  $p"
  else
    echo "WARN 缺失: $p"
  fi
done

echo ""
echo "全部核心检查通过。真机前请 dry-run / 仿真，再加 --yes。"
