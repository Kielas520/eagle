# TRON2 手眼标定结果（Kinect ↔ base_Link）

标定 JSON 保存在本目录，**纳入 eagle 仓库管理**（勿写到 `~/handeye_calibration/results`）。

**完整操作步骤** → [TRON_HANDEYE_BRINGUP.md](../document/TRON_HANDEYE_BRINGUP.md) **「标定操作手册（快速上手）」**

---

## 标定流程摘要

### 0. 环境（一次性）

```bash
bash ~/eagle/ros_ws/scripts/install_handeye_deps.sh
bash ~/eagle/ros_ws/scripts/install_kinect_ros_driver.sh
cd ~/handeye_calibration && colcon build --symlink-install
cd ~/eagle/ros_ws && colcon build --symlink-install \
  --packages-select tron_description tron_sim_pkg tron_handeye_pkg \
  --cmake-args -DPython3_EXECUTABLE=/usr/bin/python3
```

### 1. 标定前

- 用尺量 ArUco **黑色边框边长**，写入 `ros_ws/src/tron_handeye_pkg/config/tron_handeye.yaml` → `opencv_aruco_pose_node.marker_size`（默认 **0.10 m**）
- ArUco 固定在 **右臂 TCP**；`tron_tcp_pose_publisher`: `arm: right`, `source: ws`
- 设置 Kinect 序列号：`export SENSOR_SN=000030413612`（含前导零）

### 2. 终端 1 — Bringup

```bash
cd ~/eagle/Embodied
SENSOR_SN=000030413612 bash tool/tron_handeye_bringup.sh
```

### 3. 自检（另开终端）

```bash
source ~/eagle/ros_ws/setup_eagle_ros.sh
ros2 topic hz /rgb/image_raw
ros2 topic echo /end_pose --once
ros2 topic echo /aruco_single/pose --once
```

### 4. 终端 2 — 采集

```bash
cd ~/eagle/Embodied
bash tool/tron_handeye_calibrate.sh
```

- **Enter** = 采样一组（手动拖动机械臂，不发运动指令）
- **d** = 撤销上一组
- **q** = 求解并保存（≥12 组，建议 15–25 组、姿态多样）
- 板与相机距离建议 **0.35–0.55 m**

### 5. 结果文件

```
Embodied/calibration/handeye/
├── README.md
└── YYYY-MM-DD/
    └── YYYY-MM-DD_HH-MM-SS_calibration.json
```

### 6. 验证

```bash
# 命令行（bringup 仍在跑）
source ~/handeye_calibration/install/setup.bash
ros2 run handeye_calibration verify_handeye_json \
  ~/eagle/Embodied/calibration/handeye/YYYY-MM-DD/xxx_calibration.json --from-aruco

# RViz + YOLO 3D — 见 TRON_HANDEYE_BRINGUP.md §4.9
```

### 7. 加载 TF

```bash
bash tool/tron_handeye_apply_tf.sh
# 或指定 JSON
bash tool/tron_handeye_apply_tf.sh calibration/handeye/YYYY-MM-DD/xxx_calibration.json
```

---

## 参数配置

所有标定/bringup 参数（除 `SENSOR_SN`）：

```text
ros_ws/src/tron_handeye_pkg/config/tron_handeye.yaml
```

| 配置块 | 说明 |
|--------|------|
| `azure_kinect` | fps、color_resolution |
| `opencv_aruco_pose_node` | marker_size、dictionary、话题 |
| `tron_tcp_pose_publisher` | robot_ip、accid、arm、source |
| `handeye_calibration` | min_num（默认 12）、eye_to_hand |

---

## RViz 验证（三终端）

**终端 1 — RViz + 手眼 TF：**

```bash
source ~/eagle/ros_ws/setup_eagle_ros.sh
ros2 launch eagle_bringup kinect_live_3d_viz.launch.py \
  calibration_json:=/home/bbncf305/eagle/Embodied/calibration/handeye/YYYY-MM-DD/xxx_calibration.json
```

**终端 2 — YOLO 3D：**

```bash
conda activate locateanything
source ~/eagle/ros_ws/setup_eagle_ros.sh
cd ~/eagle/Embodied
python run/detect_kinect_live_yolo_3d.py --ros
```

**终端 3（可选）— 真机 URDF：**

```bash
bash tool/mirror_real_to_sim.sh --mode joints
```

Fixed Frame = **`base_Link`**。launch 已含 TF，**勿与** `tron_handeye_apply_tf.sh` **同时运行**。

---

## 相关文档

- [TRON_HANDEYE_BRINGUP.md](../document/TRON_HANDEYE_BRINGUP.md) — 详细步骤、故障排查
- [TRON_HANDEYE.md](../document/TRON_HANDEYE.md) — 原理与坐标系
- [logs/2026-07-10_pyk4a_vs_azure_ros_driver.log](logs/2026-07-10_pyk4a_vs_azure_ros_driver.log) — **为何换 ROS 驱动后识别问题消失**（根因分析）
- [BRINGUP.md](../document/BRINGUP.md) — 全量脚本索引
