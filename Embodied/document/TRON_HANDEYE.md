# TRON2 眼在手外标定（Kinect + ArUco）

将 **ArUco 标定板固定在右臂 TCP**（`grasper_base_R_Link`），Kinect 固定于传送带上方，标定 **`base_Link` ↔ `rgb_camera_link`**。

**Kinect 采集（手眼 bringup）**：使用 **azure_kinect_ros_driver** + URDF 发布 `/rgb/camera_info` 与相机 TF；ArUco 为 **handeye_camera/opencv_aruco_pose_node**。Eagle 感知脚本仍用 **pyk4a**（`Embodied/lib/kinect_utils.py`），二者独立。

标定计算复用 `handeye_calibration`；TRON2 只读 TCP 与结果目录在本仓库。

**启动方式（bringup / 采集 / 加载 TF）详见 → [BRINGUP.md](BRINGUP.md)（全量）· [TRON_HANDEYE_BRINGUP.md](TRON_HANDEYE_BRINGUP.md)（手眼详细）**

**标定结果：**

```text
~/eagle/Embodied/calibration/handeye/YYYY-MM-DD/HH-MM-SS_calibration.json
```

---

## 1. TCP 发布（对标 UR5 `/end_pose`）

| 平台 | 来源 | 接口 |
|------|------|------|
| UR5 | RTDE | `handeye_ur` |
| TRON2 | WebSocket 只读关节 + URDF FK | `tron_tcp_pose_publisher` → `/end_pose` @ `base_Link` |

**安全**：只读 `request_get_joint_state`，不发运动指令。

---

## 2. 相机坐标系与参数配置

**统一配置文件**（除 `SENSOR_SN` 外所有参数）：

```text
ros_ws/src/tron_handeye_pkg/config/tron_handeye.yaml
```

| 栈 | 帧 | 说明 |
|----|-----|------|
| 手眼标定 | `rgb_camera_link` | Azure 驱动 camera_info + OpenCV ArUco PnP |
| Eagle 感知 | `camera_color_optical_frame` | 检测脚本反投影 |

标定阶段只用 `rgb_camera_link`；对接 Eagle 时 `tron_handeye_apply_tf.sh` 可选 REP-103 桥接。

---

## 3. 一次性准备

```bash
bash ~/eagle/ros_ws/scripts/install_handeye_deps.sh

bash ~/eagle/ros_ws/scripts/install_kinect_ros_driver.sh

cd ~/handeye_calibration && colcon build --symlink-install

cd ~/eagle/ros_ws
colcon build --symlink-install --packages-select tron_description tron_sim_pkg tron_handeye_pkg \
  --cmake-args -DPython3_EXECUTABLE=/usr/bin/python3

conda activate locateanything   # opencv_aruco_pose_node（OpenCV>=4.7）
pip install websocket-client opencv-python   # 若尚未安装

mkdir -p ~/eagle/Embodied/calibration/handeye
```

需 **libk4a1.4**（Azure Kinect SDK）与 USB3 连接。

---

## 4. 标定流程

**逐步操作**见 **[TRON_HANDEYE_BRINGUP.md](TRON_HANDEYE_BRINGUP.md)「标定操作手册（快速上手）」**；下文为摘要。

### 标定前

1. 量 ArUco 边长 → 写入 `tron_handeye.yaml` 的 `marker_size`（默认 0.10 m）
2. 板固定右臂 TCP；真机连热点；Kinect USB3 + `SENSOR_SN`

### 终端 1 — Bringup

```bash
cd ~/eagle/Embodied
SENSOR_SN=你的序列号 bash tool/tron_handeye_bringup.sh
```

发布：

| 话题 | 来源 |
|------|------|
| `/rgb/image_raw` | `azure_kinect_ros_driver` |
| `/rgb/camera_info` | 驱动 + URDF |
| `/aruco_single/pose` | `opencv_aruco_pose_node` |
| `/end_pose` | TRON2 只读 TCP（WebSocket FK） |

### 终端 2 — 采集

```bash
cd ~/eagle/Embodied
bash tool/tron_handeye_calibrate.sh
```

**Enter** 采样（手动拖臂，≥12 组，建议 15–25 组）→ **q** 保存到 `Embodied/calibration/handeye/`。

### 自检（bringup 运行中）

```bash
source ~/eagle/ros_ws/setup_eagle_ros.sh
ros2 topic hz /rgb/image_raw
ros2 topic echo /end_pose --once
ros2 topic echo /aruco_single/pose --once
```

---

## 5. 标定结果 → TF 与 RViz 验证

**方式 A — RViz + 感知（推荐，含 TF，见 [TRON_HANDEYE_BRINGUP.md](TRON_HANDEYE_BRINGUP.md) §4.9）：**

```bash
# 终端 1
source ~/eagle/ros_ws/setup_eagle_ros.sh
ros2 launch eagle_bringup kinect_live_3d_viz.launch.py

# 终端 2
conda activate locateanything && source ~/eagle/ros_ws/setup_eagle_ros.sh
cd ~/eagle/Embodied && python run/detect_kinect_live_yolo_3d.py --ros

# 终端 3（可选）真机模型
bash tool/mirror_real_to_sim.sh --mode joints
```

**方式 B — 仅发布 TF（不要 RViz 时）：**

```bash
bash tool/tron_handeye_apply_tf.sh
# 或指定 JSON
bash tool/tron_handeye_apply_tf.sh calibration/handeye/.../xxx_calibration.json
PUBLISH_EAGLE_BRIDGE=true bash tool/tron_handeye_apply_tf.sh   # Eagle 光学系桥接
```

勿与方式 A 的 launch **同时**运行 apply_tf。

---

## 6. 脚本与节点

| 脚本 | 作用 |
|------|------|
| `tool/tron_handeye_bringup.sh` | Azure Kinect 驱动 + handeye ArUco + 只读 TCP |
| `tool/tron_handeye_calibrate.sh` | 交互标定 |
| `tool/tron_handeye_apply_tf.sh` | 加载 JSON → 静态 TF |

**Bringup 详细说明**：[TRON_HANDEYE_BRINGUP.md](TRON_HANDEYE_BRINGUP.md)

| 节点 | 作用 |
|------|------|
| `azure_kinect_ros_driver` + URDF | 彩色流、camera_info、相机 TF |
| `opencv_aruco_pose_node` | handeye ArUco 位姿 |
| `tron_tcp_pose_publisher` | `/end_pose` |
| `tron_handeye_static_tf` | 标定 JSON → TF |

相关：[TRON2.md](TRON2.md) · [TRON_SIM.md](TRON_SIM.md)
