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

## 参数配置

所有标定/bringup 参数（除 Kinect 序列号 `SENSOR_SN`）：

```text
ros_ws/src/tron_handeye_pkg/config/tron_handeye.yaml
```

- `handeye_calibration.min_num` — 最少采样数（默认 12，对齐 handeye_calibration）
- `tron_aruco_pose_node.marker_size` — ArUco 边长（默认 0.064 m）

## 采集

```bash
bash tool/tron_handeye_calibrate.sh
```

`result_save_path` 由脚本固定为本目录；其它标定参数来自 yaml。

## 加载标定 TF

```bash
bash tool/tron_handeye_apply_tf.sh
# 或指定文件
bash tool/tron_handeye_apply_tf.sh Embodied/calibration/handeye/2026-07-09/12-00-00_calibration.json
```

详见 [TRON_HANDEYE.md](../document/TRON_HANDEYE.md)、**[BRINGUP.md](../document/BRINGUP.md)**（§4.8 手眼标定）与 [TRON_HANDEYE_BRINGUP.md](../document/TRON_HANDEYE_BRINGUP.md)（详细参数）。
