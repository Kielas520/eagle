# Unload (G1D + Dex3) 环境变量
# 用法: source ~/eagle/Unload/env.sh

export UNLOAD_ROOT="${UNLOAD_ROOT:-$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)}"
export DATA_COLLECTION_ROOT="${DATA_COLLECTION_ROOT:-${HOME}/data_collection}"

# CycloneDDS：优先本机 unitree 预装，其次 data_collection third_party
if [[ -z "${CYCLONEDDS_HOME:-}" ]]; then
  if [[ -f "${HOME}/unitree/cyclonedds/install/lib/libddsc.so" ]]; then
    export CYCLONEDDS_HOME="${HOME}/unitree/cyclonedds/install"
  else
    export CYCLONEDDS_HOME="${DATA_COLLECTION_ROOT}/third_party/cyclonedds/install"
  fi
fi

export PATH="${HOME}/.local/bin:${CYCLONEDDS_HOME}/bin:${PATH}"

# unitree_sdk2_python：项目自带（src/robot/lib/），外部 fallback
if [[ -d "${UNLOAD_ROOT}/src/robot/lib/unitree_sdk2py" ]]; then
    export UNITREE_SDK2_PY="${UNLOAD_ROOT}/src/robot/lib"
elif [[ -d "${DATA_COLLECTION_ROOT}/third_party/unitree_sdk2_python" ]]; then
    export UNITREE_SDK2_PY="${DATA_COLLECTION_ROOT}/third_party/unitree_sdk2_python"
fi
export PYTHONPATH="${UNLOAD_ROOT}:${UNITREE_SDK2_PY}:${PYTHONPATH:-}"

# DDS 网卡（本机有线口 enp8s0，直连 G1D 工控机）
export UNLOAD_NETWORK_INTERFACE="${UNLOAD_NETWORK_INTERFACE:-enp8s0}"

# Pinocchio IK / MuJoCo 仿真：使用 conda env（系统 python 无 pinocchio）
export UNLOAD_CONDA_ENV="${UNLOAD_CONDA_ENV:-locateanything}"

unload_env_ok() {
  if [[ -f "${CYCLONEDDS_HOME}/lib/libddsc.so" ]]; then
    echo "[Unload env] CYCLONEDDS_HOME=${CYCLONEDDS_HOME}"
  else
    echo "[Unload env] 警告: CycloneDDS 未安装，请运行: bash ${UNLOAD_ROOT}/tools/setup/setup_sdk.sh" >&2
  fi
}

unload_env_ok
