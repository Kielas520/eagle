# eagle_models

模型权重目录。目录结构和 README 提交到 git，模型文件（.pt / .bin / .safetensors）不上传。

## 结构

```
eagle_models/
├── LocateAnything-3B/      # VLM 模型 (~7.3G)
│   ├── model-00001-of-00002.safetensors
│   ├── model-00002-of-00002.safetensors
│   └── ...
├── yolo/                   # YOLO 权重
│   └── yolov8s.pt          # YOLOv8s COCO (22MB)
└── ostrack/                # OSTrack 追踪
    └── pytorch_model.bin   # ViT-B/256 (355MB)
```

## 下载

```bash
# YOLO（Ultralytics 自动下载 / 项目脚本）
python Embodied/tool/yolo/download_yolo_weights.py

# LocateAnything-3B（HuggingFace）
# https://huggingface.co/nvidia/LocateAnything-3B
git clone https://huggingface.co/nvidia/LocateAnything-3B eagle_models/LocateAnything-3B

# OSTrack（ModelScope）
pip install modelscope
python -c "
from modelscope import snapshot_download
snapshot_download('damo/cv_vitb_video-single-object-tracking_ostrack',
    cache_dir='eagle_models/ostrack')
"
```

> 权重文件不上传 git（见 ../.gitignore），需要在每台机器上单独下载。
