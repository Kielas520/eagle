# Embodied

TRON2 双臂 + Azure Kinect 感知与抓取系统。

## 结构

```
Embodied/
├── main_grasp.py           # 抓取入口
├── main_detect.py          # 检测入口
├── main_viz.py             # ROS2 可视化入口
├── src/                    # 三层架构
│   ├── hardware/           #   相机 + 机器人
│   ├── vision/             #   VLM + YOLO + 追踪
│   ├── grasp/              #   抓取管线
│   ├── detect/             #   实时检测
│   ├── ros2_bridge/        #   ROS2 桥接
│   └── config/             #   配置加载
├── lib/                    # 底层库
│   ├── camera/             #   Kinect + 深度投影
│   ├── robot/              #   WebSocket + TF
│   ├── vision/             #   VLM / YOLO / OSTrack / Kalman
│   └── grasp/              #   逼近 / 执行 / 目标
├── tool/                   # 工具
│   ├── detect/             #   离线检测
│   ├── record/             #   录制
│   ├── server/             #   VLM HTTP 服务
│   └── robot/              #   机器人通信
├── scripts/                # Shell 脚本
├── config/                 # 配置 (env.sh, grasp_params.json, home.json)
├── docs/                   # 文档
├── calib_data/             # 标定结果
└── datasets/               # YOLO 训练数据
```

## 启动

### 抓取

```bash
bash scripts/grasp.sh --backend vlm --text "盒子"
bash scripts/grasp.sh --backend yolo --classes mouse
bash scripts/grasp.sh --backend vlm --loop --use-close-box-yaw --yes
```

### 检测

```bash
python main_detect.py vlm_3d
python main_detect.py yolo_3d --ros
```

### 可视化

```bash
source /opt/ros/humble/setup.bash
bash scripts/viz_ros2.sh
```

## 配置

- `config/env.sh` — 环境变量（source 后所有脚本可用）
- `config/grasp_params.json` — 抓取参数
- `config/home.json` — home/drop/via 关节位

## 依赖

```bash
pip install -e .                       # 核心
pip install -r lib/vision/requirements-yolo-track.txt   # YOLO 追踪
pip install -r lib/robot/requirements-tron2.txt         # 机器人通信
```
