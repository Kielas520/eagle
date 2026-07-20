#!/usr/bin/env bash
# Unload G1 SDK 安装：复用 data_collection third_party，安装 Python 绑定与可选仿真依赖
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
DC_ROOT="${DATA_COLLECTION_ROOT:-${HOME}/data_collection}"
TP="${DC_ROOT}/third_party"
CYCLONEDDS_HOME="${CYCLONEDDS_HOME:-${TP}/cyclonedds/install}"

echo "════════════════════════════════════════"
echo "  Unload G1 SDK 安装"
echo "  UNLOAD_ROOT=${ROOT}"
echo "  DATA_COLLECTION_ROOT=${DC_ROOT}"
echo "════════════════════════════════════════"

clone_if_missing() {
  local name="$1" url="$2" branch="${3:-}"
  local dir="${TP}/${name}"
  if [[ -d "${dir}/.git" ]]; then
    echo ">>> 已存在: ${name}"
    return 0
  fi
  [[ -d "${dir}" ]] && rm -rf "${dir}"
  echo ">>> 克隆: ${name}"
  mkdir -p "${TP}"
  if [[ -n "${branch}" ]]; then
    git clone --depth 1 -b "${branch}" "${url}" "${dir}"
  else
    git clone --depth 1 "${url}" "${dir}"
  fi
}

# ── 1. 确保 third_party 仓库存在 ─────────────────
if [[ ! -d "${DC_ROOT}" ]]; then
  echo ">>> 错误: 未找到 ${DC_ROOT}，请先部署 data_collection 或设置 DATA_COLLECTION_ROOT" >&2
  exit 1
fi

clone_if_missing cyclonedds \
  https://github.com/eclipse-cyclonedds/cyclonedds.git \
  "releases/0.10.x"

clone_if_missing unitree_sdk2_python \
  https://github.com/unitreerobotics/unitree_sdk2_python.git

# ── 2. 编译 CycloneDDS C 库 ───────────────────────
if [[ ! -f "${CYCLONEDDS_HOME}/lib/libddsc.so" ]]; then
  echo ">>> 编译 cyclonedds → ${CYCLONEDDS_HOME}"
  cmake -S "${TP}/cyclonedds" -B "${TP}/cyclonedds/build" \
    -DCMAKE_INSTALL_PREFIX="${CYCLONEDDS_HOME}" \
    -DBUILD_EXAMPLES=OFF
  cmake --build "${TP}/cyclonedds/build" --target install -j"$(nproc)"
else
  echo ">>> cyclonedds 已安装: ${CYCLONEDDS_HOME}"
fi

export CYCLONEDDS_HOME
export PATH="${HOME}/.local/bin:${CYCLONEDDS_HOME}/bin:${PATH}"

# ── 3. Python: requirements.txt + unitree_sdk2py ──
REQ="${ROOT}/requirements.txt"
echo ">>> pip 安装 ${REQ}"
pip3 install --user -r "${REQ}" || pip3 install -r "${REQ}"

echo ">>> unitree_sdk2_python（PYTHONPATH，跳过 editable pip）"
if [[ ! -d "${TP}/unitree_sdk2_python/unitree_sdk2py" ]]; then
  echo ">>> 错误: 未找到 unitree_sdk2py 源码" >&2
  exit 1
fi
echo "    ${TP}/unitree_sdk2_python → env.sh PYTHONPATH"

# ── 4. 可选：Pinocchio (conda) + requirements-sim ─
INSTALL_SIM="${INSTALL_SIM:-0}"
if [[ "${INSTALL_SIM}" == "1" ]]; then
  echo ">>> INSTALL_SIM=1：pinocchio (conda) + requirements-sim.txt"
  REQ_SIM="${ROOT}/requirements-sim.txt"
  if command -v conda >/dev/null 2>&1; then
    # shellcheck disable=SC1091
    source "$(conda info --base)/etc/profile.d/conda.sh"
    UNLOAD_CONDA_ENV="${UNLOAD_CONDA_ENV:-lerobot}"
    if conda env list | awk '{print $1}' | grep -qx "${UNLOAD_CONDA_ENV}"; then
      echo ">>> conda env ${UNLOAD_CONDA_ENV}: pinocchio"
      conda install -y -n "${UNLOAD_CONDA_ENV}" -c conda-forge \
        "pinocchio>=3.0.0,<4.0.0" ffmpeg || true
      conda run -n "${UNLOAD_CONDA_ENV}" pip install -r "${REQ_SIM}"
    else
      conda install -y -c conda-forge "pinocchio>=3.0.0,<4.0.0" ffmpeg || true
      pip3 install --user -r "${REQ_SIM}" || pip3 install -r "${REQ_SIM}"
    fi
  else
    echo ">>> 警告: 未找到 conda，请手动: conda install -c conda-forge pinocchio" >&2
    pip3 install --user -r "${REQ_SIM}" || pip3 install -r "${REQ_SIM}"
  fi
  LEROBOT_DIR="${TP}/lerobot"
  if [[ ! -d "${LEROBOT_DIR}/.git" ]]; then
    git clone --depth 1 https://github.com/huggingface/lerobot.git "${LEROBOT_DIR}"
  fi
  pip3 install --user -e "${LEROBOT_DIR}[unitree_g1]" || \
    echo ">>> 警告: lerobot[unitree_g1] 安装失败，可稍后重试" >&2
fi

# ── 5. 日志目录 ─────────────────────────────────
mkdir -p "${ROOT}/log"

echo ""
echo "════════════════════════════════════════"
echo "  核心 SDK 安装完成"
echo "  请执行:"
echo "    source ${ROOT}/env.sh"
echo "    bash ${ROOT}/tools/setup/verify_sdk.sh"
echo ""
echo "  MuJoCo/LeRobot 仿真（可选）:"
echo "    INSTALL_SIM=1 bash ${ROOT}/tools/setup_sdk.sh"
echo "════════════════════════════════════════"
