#!/usr/bin/env bash
# Eagle ROS2 RViz 3D 可视化 — 一键启动
# 替代原 ros_ws/
set -eo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source "$SCRIPT_DIR/../config/env.sh"

echo "=== Eagle 3D Viz ==="

# 检查 ROS2
if [ ! -f /opt/ros/humble/setup.bash ]; then
    echo "[error] ROS2 Humble 未安装"
    exit 1
fi
source /opt/ros/humble/setup.bash

# 自动检查标定 JSON
CALIB_JSON="${CALIB_JSON:-}"
if [ -z "$CALIB_JSON" ]; then
    LATEST=$(find "$EAGLE_CALIB_DATA" -name "*_calibration.json" -type f 2>/dev/null | sort | tail -1)
    if [ -n "$LATEST" ]; then
        CALIB_JSON="$LATEST"
        echo "[info] 自动加载标定: $(basename "$(dirname "$CALIB_JSON")")/$(basename "$CALIB_JSON")"
    else
        echo "[warn] 未找到标定 JSON，跳过 TF 发布"
    fi
fi

# 启动主程序（Python 内使用 rclpy + markers）
echo "[info] 启动 viz 节点..."
cd "$EAGLE_EMBODIED"
exec python main_viz.py
