#!/usr/bin/env bash
# TRON2 / Kinect 手眼标定 ROS 依赖（Ubuntu 22.04 + Humble）
set -euo pipefail

ROS_APT_LIST="/etc/apt/sources.list.d/ros2.list"
KEYRING="/usr/share/keyrings/ros-archive-keyring.gpg"

_fetch_ros_key() {
  local dst="$1"
  local tmp="${dst}.tmp.$$"
  local urls=(
    "https://mirrors.ustc.edu.cn/rosdistro/ros.key"
    "https://gitee.com/mirrors/rosdistro/raw/master/ros.key"
    "https://raw.githubusercontent.com/ros/rosdistro/master/ros.key"
  )
  for url in "${urls[@]}"; do
    echo "  尝试下载密钥: ${url}"
    if curl -fsSL --connect-timeout 15 --max-time 120 "$url" -o "$tmp" 2>/dev/null \
      && [ -s "$tmp" ]; then
      sudo install -m 0644 "$tmp" "$dst"
      rm -f "$tmp"
      echo "  密钥已写入 ${dst}"
      return 0
    fi
    rm -f "$tmp"
  done
  return 1
}

echo "==> 检查 ROS 2 apt 源"
if [ ! -f "$ROS_APT_LIST" ]; then
  echo "未找到 ${ROS_APT_LIST}，需要先添加 ROS 2 软件源（否则无法 apt install ros-humble-*）"
  CODENAME="$(. /etc/os-release && echo "${UBUNTU_CODENAME:-jammy}")"
  ARCH="$(dpkg --print-architecture)"

  sudo apt update
  sudo apt install -y curl gnupg lsb-release ca-certificates

  if [ ! -s "$KEYRING" ]; then
    echo "==> 导入 ROS apt 密钥（GitHub 可能较慢，将依次尝试 USTC/Gitee/官方）"
    if ! _fetch_ros_key "$KEYRING"; then
      echo "[error] 无法下载 ros.key，请手动执行后重跑本脚本:" >&2
      echo "  curl -fsSL --connect-timeout 30 https://mirrors.ustc.edu.cn/rosdistro/ros.key \\" >&2
      echo "    | sudo tee ${KEYRING} >/dev/null" >&2
      exit 1
    fi
  else
    echo "已存在密钥 ${KEYRING}"
  fi

  # USTC 文档使用 http://mirrors.ustc.edu.cn/ros2/ubuntu
  # 可设 ROS_APT_MIRROR=packages.ros.org/ros2/ubuntu 使用官方源
  ROS_MIRROR="${ROS_APT_MIRROR:-mirrors.ustc.edu.cn/ros2/ubuntu}"
  ROS_SCHEME="${ROS_APT_SCHEME:-http}"
  echo "==> 写入 ${ROS_APT_LIST} （${ROS_SCHEME}://${ROS_MIRROR}）"
  echo "deb [arch=${ARCH} signed-by=${KEYRING}] ${ROS_SCHEME}://${ROS_MIRROR} ${CODENAME} main" \
    | sudo tee "$ROS_APT_LIST" >/dev/null
  sudo apt update
else
  echo "已存在 ${ROS_APT_LIST}"
fi

echo "==> 安装通用 apt 依赖"
sudo apt install -y \
  python3-opencv \
  python3-numpy \
  python3-yaml \
  python3-scipy \
  python3-colcon-common-extensions \
  python3-pip

echo "==> 安装 ROS Humble 包"
if ! sudo apt install -y \
  python3-transforms3d \
  ros-humble-xacro \
  ros-humble-cv-bridge \
  ros-humble-image-transport \
  ros-humble-robot-state-publisher \
  ros-humble-joint-state-publisher \
  ros-humble-tf2-ros \
  ros-humble-tf2-geometry-msgs \
  ros-humble-tf-transformations; then
  echo "[error] ros-humble 包安装失败。请确认 ${ROS_APT_LIST} 可用后重试。" >&2
  exit 1
fi

echo "==> 安装 pip 依赖（系统 Python）"
python3 -m pip install --user websocket-client

echo "==> 验证（系统 Python）"
set +u
# shellcheck disable=SC1091
source /opt/ros/humble/setup.bash
set -e
python3 -c "import xacro; import websocket; print('OK: xacro + websocket')"
python3 -c "import tf_transformations; print('OK: tf_transformations')" \
  || echo "[warn] tf_transformations 仍不可用，请: sudo apt install ros-humble-tf-transformations python3-transforms3d"

echo "==> 验证（conda locateanything，手眼 bringup 实际环境）"
if [ -f "${HOME}/miniconda3/etc/profile.d/conda.sh" ]; then
  # shellcheck disable=SC1091
  source "${HOME}/miniconda3/etc/profile.d/conda.sh"
  if conda env list | grep -q '^locateanything '; then
    conda activate locateanything
    export PYTHONPATH="/usr/lib/python3/dist-packages:${PYTHONPATH:-}"
    python3 -c "import tf_transformations; print('OK: conda + tf_transformations')" \
      || echo "[warn] conda 仍缺 transforms3d: pip install transforms3d 或 apt install python3-transforms3d"
    conda deactivate 2>/dev/null || true
  fi
fi

if ! dpkg -s libk4a1.4-dev >/dev/null 2>&1; then
  echo "[提示] 未检测到 libk4a1.4-dev（Azure Kinect SDK）"
fi

K4A="${HOME}/Azure_Kinect_ROS_Driver"
if [ ! -f "${K4A}/install/setup.bash" ]; then
  echo "[提示] 未编译 azure_kinect_ros_driver，手眼 bringup 需要："
  echo "  bash ~/eagle/ros_ws/scripts/install_kinect_ros_driver.sh"
fi

HANDEYE="${HOME}/handeye_calibration"
[ -f "${HANDEYE}/install/setup.bash" ] || echo "[提示] 未编译 handeye_calibration: ${HANDEYE}"

echo ""
echo "完成。运行:"
echo "  cd ~/eagle/Embodied && bash tool/tron_handeye_bringup.sh"
