#!/usr/bin/env bash
# 在 locateanything 环境中微调 YOLO（鼠标检测）
# 用法：
#   cd ~/eagle/Embodied
#   bash tool/train_yolo_mouse.sh

set -euo pipefail

ROOT="$(cd "$(dirname "$0")/.." && pwd)"
DATA_YAML="${ROOT}/datasets/mouse/data.yaml"
MODEL="${MODEL:-yolov8s.pt}"
IMGSZ="${IMGSZ:-1280}"
EPOCHS="${EPOCHS:-100}"
BATCH="${BATCH:-8}"
DEVICE="${DEVICE:-0}"
PROJECT="${PROJECT:-runs/mouse}"
NAME="${NAME:-yolov8s_mouse}"

if [[ ! -f "${DATA_YAML}" ]]; then
  echo "Error: ${DATA_YAML} not found. See document/YOLO_TRAIN.md"
  exit 1
fi

conda run -n locateanything yolo detect train \
  data="${DATA_YAML}" \
  model="${MODEL}" \
  imgsz="${IMGSZ}" \
  epochs="${EPOCHS}" \
  batch="${BATCH}" \
  device="${DEVICE}" \
  project="${PROJECT}" \
  name="${NAME}" \
  patience=20 \
  save=True \
  plots=True

echo ""
echo "训练完成。最佳权重通常在："
echo "  ${ROOT}/${PROJECT}/${NAME}/weights/best.pt"
echo "部署：复制到 /home/qingyan/eagle_models/yolo/mouse_best.pt"
echo "  并修改 run/detect_kinect_live_yolo_3d.py 中 YOLO_MODEL 与 TARGET_CLASSES=\"mouse\""
