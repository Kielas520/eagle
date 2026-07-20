#!/usr/bin/env bash
# ==============================================================================
# 模型权重下载脚本
# 将所有模型下载到 ~/eagle_models/
# ==============================================================================
set -euo pipefail

MODEL_ROOT="${MODEL_ROOT:-$HOME/eagle_models}"
echo "=========================================="
echo " 模型下载脚本"
echo " 目标目录: $MODEL_ROOT"
echo "=========================================="

# ── 1. YOLO 权重 ──
echo ""
echo "── [1/3] 下载 YOLO 权重 ──"
YOLO_DIR="$MODEL_ROOT/yolo"
mkdir -p "$YOLO_DIR"

if [ -f "$YOLO_DIR/yolov8s.pt" ] && [ "$(stat -c%s "$YOLO_DIR/yolov8s.pt" 2>/dev/null || echo 0)" -gt 1000000 ]; then
    echo "  [skip] $YOLO_DIR/yolov8s.pt 已存在"
else
    echo "  下载 yolov8s.pt ..."
    python -c "
from ultralytics import YOLO
import shutil
model = YOLO('yolov8s.pt')
src = model.ckpt_path
import os
dest = os.path.join('$YOLO_DIR', 'yolov8s.pt')
if src and os.path.isfile(src) and os.path.abspath(src) != os.path.abspath(dest):
    shutil.copy2(src, dest)
    print(f'  [ok] {dest} ({os.path.getsize(dest)//1024} KB)')
elif src:
    print(f'  [ok] 已在目标位置: {src}')
else:
    print('  [err] 下载失败')
"
fi

# ── 2. LocateAnything-3B ──
echo ""
echo "── [2/3] 下载 LocateAnything-3B (约 7.3G) ──"
LA_DIR="$MODEL_ROOT/LocateAnything-3B"
mkdir -p "$LA_DIR"

# 检查是否有模型权重文件
if [ -f "$LA_DIR/config.json" ] && [ -f "$LA_DIR/model-00001-of-00002.safetensors" ]; then
    echo "  [skip] LocateAnything-3B 模型文件已存在"
else
    echo "  正在从 HuggingFace 下载 ..."
    python -c "
from huggingface_hub import snapshot_download
import os
# 如果目录已有部分文件（如 .cache, .gitattributes），不删除它们
snapshot_download(
    'nvidia/LocateAnything-3B',
    local_dir='$LA_DIR',
    local_dir_use_symlinks=False,
    ignore_patterns=['*.md', 'assets/*'],
)
print('  [ok] LocateAnything-3B 下载完成')
"
fi

# ── 3. OSTrack ──
echo ""
echo "── [3/3] 下载 OSTrack (约 355M) ──"
OSTRACK_DIR="$MODEL_ROOT/ostrack"
mkdir -p "$OSTRACK_DIR"

if [ -f "$OSTRACK_DIR/pytorch_model.bin" ] && [ "$(stat -c%s "$OSTRACK_DIR/pytorch_model.bin" 2>/dev/null || echo 0)" -gt 100000000 ]; then
    echo "  [skip] OSTrack 模型文件已存在"
else
    echo "  正在从 ModelScope 下载 ..."
    python -c "
from modelscope import snapshot_download
import shutil, os

# ModelScope 下载到缓存
cache = snapshot_download(
    'damo/cv_vitb_video-single-object-tracking_ostrack',
)

# 复制到目标目录
target = '$OSTRACK_DIR'
for f in os.listdir(cache):
    src = os.path.join(cache, f)
    dst = os.path.join(target, f)
    if os.path.isfile(src):
        if not os.path.exists(dst) or os.path.getsize(src) != os.path.getsize(dst):
            shutil.copy2(src, dst)
            print(f'  [ok] {f}')
        else:
            print(f'  [skip] {f} 已存在')

print('  [ok] OSTrack 下载完成')
"
fi

echo ""
echo "=========================================="
echo " 所有模型下载完成!"
echo " 目录: $MODEL_ROOT"
echo ""
ls -lh "$YOLO_DIR"/*.pt 2>/dev/null || echo "  (yolo: 无 .pt 文件)"
ls -lh "$LA_DIR"/*.safetensors 2>/dev/null || echo "  (LocateAnything-3B: 无 .safetensors 文件)"
ls -lh "$OSTRACK_DIR"/*.bin 2>/dev/null || echo "  (ostrack: 无 .bin 文件)"
echo "=========================================="
