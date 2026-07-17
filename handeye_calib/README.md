# handeye_calib

TRON2 双臂 + Azure Kinect 手眼标定（独立 Python，零 ROS 依赖）。

对标原 ROS `tron_handeye_pkg`，标定方法、数据流、输出格式完全兼容。

## 快速开始

```bash
conda activate locateanything
cd handeye_calib
python -m src.main --marker-size 0.064 --arm right
```

## 架构

```
src/
├── main.py              # 入口：组装各层、解析 CLI
├── config/
│   ├── defaults.yaml    # 全局默认配置
│   └── loader.py        # YAML + 环境变量覆盖
├── task/
│   ├── schema.py        # dataclass 数据模型
│   ├── collector.py     # Rich UI 实时采集 + 状态机
│   └── solver.py        # Tsai-Lenz 求解 + JSON 保存
└── hardware/
    ├── interface.py     # CameraProtocol / RobotProtocol
    ├── camera.py        # KinectArucoCamera (pyk4a)
    └── robot.py         # Tron2Robot (WebSocket)
```

## 运行方式

| 模式 | 命令 |
|------|------|
| 默认 | `python -m src.main` |
| 自定义配置 | `python -m src.main -c my.yaml` |
| 环境变量覆盖 | `HAND_EYE_CAMERA__MARKER_SIZE=0.10 python -m src.main` |
| 指定手臂 | `python -m src.main --arm left` |

## 标定流程

```
[Enter] 采样 → [d] 撤销 → [q] 求解保存 → Ctrl+C 退出
```

结果保存至 `Embodied/calib_data/handeye/<日期>/`。
