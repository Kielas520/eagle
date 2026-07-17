#!/usr/bin/env bash
# LocateAnything 抓取：默认读取 tool/grasp_params.json。真机须本人加 --yes。
set -euo pipefail

EMBODIED="$(cd "$(dirname "$0")/.." && pwd)"
# shellcheck disable=SC1091
source "$HOME/miniconda3/etc/profile.d/conda.sh"
conda activate locateanything

export ROBOT_TYPE="${ROBOT_TYPE:-DACH_TRON2A}"
export PYTHONUNBUFFERED=1

PARAMS="${GRASP_PARAMS:-$EMBODIED/tool/grasp_params.json}"

echo "cwd: $EMBODIED | env: locateanything"
echo "params: $PARAMS"
echo "⚠️  默认 dry-run。改参数请编辑 grasp_params.json；真机自行追加 --yes。"
echo "流程: home(双臂) → 抓 → via(右) → drop开爪(右) → via(右) → home(右)；左手锁定"
echo "连续: bash tool/locate_grasp.sh --loop   # 多目标近→远，扫完再扫；Ctrl+C 停"
echo "斜放抓短边: --use-box-yaw → Y移到(当前X∩长边直线)交点 → 转爪 → 沿该朝向(长边)逼近"
echo "ArUco朝向: grasp_params.json → aruco_yaw（DICT_4X4 id0 25mm）；有码时优先覆盖 yaw"
echo "追踪: vision.locate.tracker.kind=ostrack（默认）；关: --tracker none"
echo "ROI: bash tool/draw_grasp_roi.sh 划定；vision.roi.enabled=true 时只抓 ROI 内"
echo "视觉窗: 默认开启（同 preview 叠加）；关窗用 --no-show-vision"
echo "示例: bash tool/locate_grasp.sh --loop --text 盒子 --use-close-box-yaw --yes"
echo ""

exec python "$EMBODIED/run/locate_grasp_once.py" --params "$PARAMS" "$@"
