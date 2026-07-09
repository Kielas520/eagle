#!/usr/bin/env bash
# 从 eagle 标定结果 JSON 发布 base_Link → rgb_camera_link 静态 TF
set -eo pipefail

EMBODIED="$(cd "$(dirname "$0")/.." && pwd)"
RESULT_DIR="$EMBODIED/calibration/handeye"
JSON="${1:-}"

# shellcheck disable=SC1091
source "$(dirname "$0")/_handeye_env.sh"

if [ -z "$JSON" ]; then
  JSON="$(find "$RESULT_DIR" -name '*_calibration.json' -type f 2>/dev/null | sort | tail -1)"
fi

if [ -z "$JSON" ] || [ ! -f "$JSON" ]; then
  echo "[error] 未找到标定 JSON。请先运行: bash tool/tron_handeye_calibrate.sh" >&2
  echo "  或: bash tool/tron_handeye_apply_tf.sh /path/to/xxx_calibration.json" >&2
  exit 1
fi

JSON="$(readlink -f "$JSON")"
BRIDGE="${PUBLISH_EAGLE_BRIDGE:-}"

_handeye_deactivate_conda
_handeye_source_ros

CONFIG="$(_handeye_config_file)"

echo "config: $CONFIG"
echo "加载标定: $JSON"
if [ -n "$BRIDGE" ]; then
  echo "publish_eagle_bridge (env 覆盖): $BRIDGE"
else
  echo "publish_eagle_bridge: 使用 yaml 中 tron_handeye_static_tf.publish_eagle_bridge"
fi

exec ros2 launch tron_handeye_pkg tron_handeye_static_tf.launch.py \
  config_file:="$CONFIG" \
  calibration_json:="$JSON" \
  publish_eagle_bridge:="$BRIDGE" \
  "${@:2}"
