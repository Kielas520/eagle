# eagle_models

模型权重目录（gitignored）。

## 结构

```
eagle_models/
├── LocateAnything-3B/  # VLM 模型
├── yolo/               # YOLO 权重
│   ├── yolov8n.pt
│   └── yolov8s.pt
└── ostrack/            # OSTrack 模型
```

## 下载

```bash
# YOLO
python Embodied/tool/yolo/download_yolo_weights.py

# LocateAnything-3B (HuggingFace)
# https://huggingface.co/nvidia/LocateAnything-3B
```
