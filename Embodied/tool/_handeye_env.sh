#!/usr/bin/env bash
# TRON2 手眼标定脚本共用环境（source，勿直接执行）

_handeye_source_ros() {
  HANDEYE_WS="${HANDEYE_WS:-${HOME}/handeye_calibration}"

  set +u
  if [ -f /opt/ros/humble/setup.bash ]; then
    # shellcheck disable=SC1091
    source /opt/ros/humble/setup.bash
  fi
  if [ -f "${HOME}/eagle/ros_ws/setup_eagle_ros.sh" ]; then
    # shellcheck disable=SC1091
    source "${HOME}/eagle/ros_ws/setup_eagle_ros.sh"
  else
    echo "[error] 未找到 ~/eagle/ros_ws/setup_eagle_ros.sh" >&2
    return 1
  fi
  if [ -f "${HANDEYE_WS}/install/setup.bash" ]; then
    # shellcheck disable=SC1091
    source "${HANDEYE_WS}/install/setup.bash"
  else
    echo "[error] 请先编译 handeye_calibration:" >&2
    echo "  cd ${HANDEYE_WS} && colcon build --symlink-install" >&2
    return 1
  fi
  AZURE_KINECT_WS="${AZURE_KINECT_WS:-${HOME}/Azure_Kinect_ROS_Driver}"
  if [ -f "${AZURE_KINECT_WS}/install/setup.bash" ]; then
    # shellcheck disable=SC1091
    source "${AZURE_KINECT_WS}/install/setup.bash"
  fi
  set -e
  export HANDEYE_WS
  _handeye_prepend_conda_pythonpath
}

_handeye_prepend_conda_pythonpath() {
  # source ROS 后 dist-packages 可能排在 conda 前，导致 cv2 4.5 覆盖 4.11
  if [ -z "${CONDA_PREFIX:-}" ]; then
    return 0
  fi
  local pyver
  pyver="$(python3 -c 'import sys; print(f"{sys.version_info.major}.{sys.version_info.minor}")')"
  local conda_sp="${CONDA_PREFIX}/lib/python${pyver}/site-packages"
  if [ ! -d "$conda_sp" ]; then
    return 0
  fi
  case ":${PYTHONPATH:-}:" in
    *":${conda_sp}:"*) ;;
    *) export PYTHONPATH="${conda_sp}:${PYTHONPATH:-}" ;;
  esac

  # transforms3d 优先用 conda（pip install transforms3d）；勿把 dist-packages 放 PYTHONPATH 最前
  if ! python3 -c "import transforms3d" 2>/dev/null; then
    if [ -d /usr/lib/python3/dist-packages ]; then
      case ":${PYTHONPATH:-}:" in
        *":/usr/lib/python3/dist-packages:"*) ;;
        *) export PYTHONPATH="${PYTHONPATH:-}:/usr/lib/python3/dist-packages" ;;
      esac
    fi
  fi
}

_handeye_check_deps() {
  local missing=0

  if ! ros2 pkg prefix azure_kinect_ros_driver >/dev/null 2>&1; then
    echo "[error] 未找到 azure_kinect_ros_driver" >&2
    echo "  bash ~/eagle/ros_ws/scripts/install_kinect_ros_driver.sh" >&2
    echo "  或设置 AZURE_KINECT_WS 并 source 其 install/setup.bash" >&2
    missing=1
  fi

  local aruco_python="${HANDEYE_CONDA_PYTHON:-${HOME}/miniconda3/envs/locateanything/bin/python}"
  if [ ! -x "$aruco_python" ]; then
    aruco_python="$(command -v python3)"
  fi
  if ! "$aruco_python" -c "import cv2; import cv2.aruco as a; assert hasattr(a, 'ArucoDetector')" 2>/dev/null; then
    echo "[error] OpenCV 过旧或无 ArucoDetector（opencv_aruco_pose_node 需要 OpenCV>=4.7）" >&2
    "$aruco_python" -c "import cv2; print('  cv2', cv2.__version__, cv2.__file__)" 2>/dev/null || true
    echo "  conda activate locateanything && pip install opencv-python" >&2
    echo "  或 export HANDEYE_CONDA_PYTHON=/path/to/python" >&2
    missing=1
  fi

  if ! python3 -c "import tf_transformations" 2>/dev/null; then
    echo "[error] 缺少 tf_transformations（conda 下常因缺 transforms3d）" >&2
    echo "  sudo apt install -y ros-humble-tf-transformations python3-transforms3d" >&2
    echo "  conda activate locateanything && pip install transforms3d" >&2
    echo "  source /opt/ros/humble/setup.bash" >&2
    missing=1
  fi

  if ! python3 -c "import websocket" 2>/dev/null; then
    echo "[error] 缺少 websocket-client（TRON2 只读 TCP）" >&2
    echo "  pip install websocket-client  # 在 locateanything 环境" >&2
    missing=1
  fi

  if ! python3 -c "import rclpy" 2>/dev/null; then
    echo "[error] 缺少 rclpy（请 source /opt/ros/humble/setup.bash）" >&2
    missing=1
  fi

  if ! ldconfig -p 2>/dev/null | grep -qE 'libk4a\.so' && \
     ! compgen -G '/usr/lib/x86_64-linux-gnu/libk4a.so*' >/dev/null 2>&1; then
    echo "[warn] 未检测到 libk4a，Kinect 可能无法打开（需 Azure Kinect SDK / libk4a1.4）" >&2
  fi

  if [ "$missing" -ne 0 ]; then
    return 1
  fi
  return 0
}

_handeye_deactivate_conda() {
  if [ -f "${HOME}/miniconda3/etc/profile.d/conda.sh" ] && [ -n "${CONDA_DEFAULT_ENV:-}" ]; then
    # shellcheck disable=SC1091
    source "${HOME}/miniconda3/etc/profile.d/conda.sh"
    conda deactivate 2>/dev/null || true
  fi
}

_handeye_config_file() {
  if [ -n "${TRON_HANDEYE_CONFIG:-}" ] && [ -f "${TRON_HANDEYE_CONFIG}" ]; then
    echo "${TRON_HANDEYE_CONFIG}"
    return 0
  fi
  local pkg
  pkg="$(ros2 pkg prefix tron_handeye_pkg 2>/dev/null)" || {
    echo "[error] 未找到 tron_handeye_pkg，请先 colcon build 并 source ros_ws" >&2
    return 1
  }
  echo "${pkg}/share/tron_handeye_pkg/config/tron_handeye.yaml"
}
