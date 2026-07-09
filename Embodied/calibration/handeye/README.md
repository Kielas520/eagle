# TRON2 手眼标定结果（Kinect ↔ base_Link）

标定 JSON 与关节角 CSV 保存在本目录，**纳入 eagle 仓库管理**（勿写到 `~/handeye_calibration/results`）。

## 目录结构

```
Embodied/calibration/handeye/
├── README.md
└── YYYY-MM-DD/
    ├── HH-MM-SS_calibration.json   # handeye_calibration_node 按 q 保存
    └── joint_angles.csv          # 同次标定的关节记录（若有）
```

## 采集时指定保存路径

```bash
bash tool/tron_handeye_calibrate.sh
```

或：

```bash
ros2 run handeye_calibration handeye_calibration_node --ros-args \
  -p result_save_path:=$HOME/eagle/Embodied/calibration/handeye \
  ...
```

## 加载标定 TF

```bash
bash tool/tron_handeye_apply_tf.sh
# 或指定文件
bash tool/tron_handeye_apply_tf.sh Embodied/calibration/handeye/2026-07-09/12-00-00_calibration.json
```

详见 [TRON_HANDEYE.md](../document/TRON_HANDEYE.md)、**[BRINGUP.md](../document/BRINGUP.md)**（§4.8 手眼标定）与 [TRON_HANDEYE_BRINGUP.md](../document/TRON_HANDEYE_BRINGUP.md)（详细参数）。
