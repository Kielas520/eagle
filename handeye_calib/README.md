# handeye_calib

TRON2 + Azure Kinect 手眼标定（独立，零 ROS 依赖）。

## 启动

```bash
conda activate locateanything
python -m src.main --marker-size 0.064 --arm right
```

## 结构

```
handeye_calib/
├── src/
│   ├── main.py             # 入口 (CLI + 组装)
│   ├── config/             # defaults.yaml + loader
│   ├── task/               # collector (Rich UI) + solver (Tsai-Lenz)
│   └── hardware/           # camera (pyk4a) + robot (WebSocket) + interface
├── docs/
├── pyproject.toml
└── requirements-handeye-conda.txt
```

## 流程

```
[Enter] 采样 — 同时捕获 TCP + ArUco 位姿
[d] 撤销
[q] 求解 (Tsai-Lenz) → 保存 JSON
```

## 输出

标定结果保存至 `Embodied/calib_data/handeye/<日期>/`，格式兼容原 ROS 标定。
