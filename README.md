# Eagle

TRON2 双臂 + Azure Kinect 具身智能抓取系统。

## 项目结构

```
eagle/
├── Embodied/              # 主项目：感知 + 抓取
│   ├── src/               #   三层架构 (hardware / vision / grasp / detect)
│   ├── lib/               #   底层库 (camera / robot / vision / grasp)
│   ├── main_grasp.py      #   抓取入口
│   ├── main_detect.py     #   检测入口
│   ├── main_viz.py        #   ROS2 可视化入口
│   ├── tool/              #   工具 (detect / record / server / robot)
│   ├── scripts/           #   Shell 脚本 (robot / train / grasp)
│   ├── config/            #   配置文件
│   └── docs/              #   文档
├── handeye_calib/         # 手眼标定（独立，零 ROS 依赖）
├── eagle_models/           # 模型权重（gitignored）
└── ros_ws/                # 已删除，由 src/ros2_bridge/ 替代
```

## 快速开始

```bash
conda activate locateanything
cd Embodied

# 抓取
bash scripts/grasp.sh --backend vlm --text "盒子"           # VLM 预览
bash scripts/grasp.sh --backend yolo --classes mouse         # YOLO 预览
bash scripts/grasp.sh --backend vlm --loop --yes             # 真机连续抓取

# 检测
python main_detect.py vlm_3d
python main_detect.py yolo_3d --ros

# 标定
cd ../handeye_calib && python -m src.main --marker-size 0.064 --arm right
```

## 文档

| 文档 | 内容 |
|------|------|
| [架构设计](Embodied/docs/design/architecture.md) | 三层架构 + 数据流 |
| [环境配置](Embodied/docs/env-setup/python.md) | Conda + 依赖 + 模型 |
| [抓取启动](Embodied/docs/startup/grasp.md) | VLM / YOLO 抓取 |
| [检测启动](Embodied/docs/startup/detect.md) | 实时检测 |
| [手眼标定](Embodied/docs/startup/calibration.md) | 标定操作 |

## 硬件

- TRON2A 双臂机器人（逐际动力）
- Azure Kinect DK
- RTX 3090 24GB
