#!/usr/bin/env bash
# 兼容入口 → tool/train_yolo_mouse.sh
exec "$(cd "$(dirname "$0")/.." && pwd)/tool/train_yolo_mouse.sh" "$@"
