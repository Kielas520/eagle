# 实时检测启动

## VLM 2D

```bash
conda activate locateanything
python main_detect.py vlm_2d
# 或在文件中修改 TEXT / MODE 后：
python run/detect_kinect_live.py
```

## VLM 3D + 深度

```bash
python main_detect.py vlm_3d
python main_detect.py vlm_3d --ros    # + ROS2 发布
```

## YOLO 2D / 3D

```bash
python main_detect.py yolo_2d
python main_detect.py yolo_3d
python main_detect.py yolo_3d --ros
```

## 按键

| 键 | 功能 |
|----|------|
| q | 退出 |
| i | 强制 VLM 重新推理 |

## 配置

- VLM: 修改 `run/detect_kinect_live.py` 顶部 `TEXT` / `MODE` 等
- YOLO: 修改 `run/detect_kinect_live_yolo.py` 顶部 `YOLO_MODEL` / `TARGET_CLASSES`
