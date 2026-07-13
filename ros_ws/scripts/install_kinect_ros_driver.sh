#!/usr/bin/env bash
# 编译 Azure Kinect ROS 2 驱动（handeye_camera/azure_kinect.launch.py 依赖）
set -euo pipefail

AZURE_KINECT_WS="${AZURE_KINECT_WS:-${HOME}/Azure_Kinect_ROS_Driver}"
BRANCH="${AZURE_KINECT_BRANCH:-humble-devel}"
REPO="${AZURE_KINECT_REPO:-https://github.com/TeamSOBITS/azure_kinect_ros_driver.git}"
PROXY_REPO="https://ghproxy.net/${REPO}"

if ! dpkg -s libk4a1.4-dev >/dev/null 2>&1; then
  echo "[warn] 未检测到 libk4a1.4-dev（Azure Kinect Sensor SDK）"
  echo "  可运行驱动包内 install.sh，或见: https://github.com/microsoft/Azure-Kinect-Sensor-SDK"
fi

_clone_driver() {
  local url="$1"
  echo "  尝试: ${url}"
  git clone -b "${BRANCH}" --depth 1 "${url}" "${AZURE_KINECT_WS}/src/azure_kinect_ros_driver"
}

if [ ! -d "${AZURE_KINECT_WS}/src/azure_kinect_ros_driver/.git" ]; then
  echo "==> 克隆 azure_kinect_ros_driver 到 ${AZURE_KINECT_WS}"
  mkdir -p "${AZURE_KINECT_WS}/src"
  rm -rf "${AZURE_KINECT_WS}/src/azure_kinect_ros_driver"
  if ! _clone_driver "${REPO}"; then
    echo "[warn] 直连 GitHub 失败，改用 ghproxy 镜像..."
    _clone_driver "${PROXY_REPO}"
  fi
fi

echo "==> 编译 ${AZURE_KINECT_WS}"
set +u
# shellcheck disable=SC1091
source /opt/ros/humble/setup.bash
set -e
cd "${AZURE_KINECT_WS}"
# 避免 /usr/local 下自编译 OpenCV 与 ros-humble-cv-bridge 链接冲突
colcon build --symlink-install \
  --cmake-args \
    -DCMAKE_IGNORE_PATH=/usr/local \
    -DOpenCV_DIR=/usr/lib/x86_64-linux-gnu/cmake/opencv4

echo ""
echo "完成。每个终端使用前 source："
echo "  source ${AZURE_KINECT_WS}/install/setup.bash"
echo "或设置 AZURE_KINECT_WS=${AZURE_KINECT_WS}（_handeye_env.sh 会自动 source）"
