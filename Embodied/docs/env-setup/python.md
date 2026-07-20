# Python 环境

## Conda 环境

```bash
conda create -n locateanything python=3.10 -y
conda activate locateanything
```

## 核心依赖

```bash
# 基础（pyproject.toml 已声明）
pip install -e .

# 视觉追踪
pip install -r lib/vision/requirements-yolo-track.txt

# 机器人通信
pip install -r lib/robot/requirements-tron2.txt

# 终端 UI
pip install rich pyyaml
```

## 外部模型

```
eagle_models/           # 项目根目录，gitignored
├── LocateAnything-3B/  # VLM 模型权重
├── yolo/
│   └── yolov8s.pt      # YOLO 权重
└── ostrack/            # OSTrack 权重
```

配置路径见 `config/env.sh`。

## ROS2（可选，仅可视化）

```bash
source /opt/ros/humble/setup.bash
bash scripts/viz_ros2.sh
```
