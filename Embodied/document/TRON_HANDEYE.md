# TRON2 眼在手外标定（Kinect + ArUco）

将 **ArUco 标定板固定在右臂 TCP**（`grasper_base_R_Link`），Kinect 固定于传送带上方，标定 **`base_Link` ↔ `rgb_camera_link`**。

**Kinect 采集**：与 Eagle 感知相同，使用 **pyk4a / libk4a**（`Embodied/lib/kinect_utils.py` 同一套），**不使用** `azure_kinect_ros_driver`。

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
| 手眼标定 | `rgb_camera_link` | pyk4a 内参 + OpenCV ArUco PnP |
| Eagle 感知 | `camera_color_optical_frame` | 检测脚本反投影 |

标定阶段只用 `rgb_camera_link`；对接 Eagle 时 `tron_handeye_apply_tf.sh` 可选 REP-103 桥接。

---

## 3. 一次性准备

```bash
bash ~/eagle/ros_ws/scripts/install_handeye_deps.sh

cd ~/handeye_calibration && colcon build --symlink-install

cd ~/eagle/ros_ws
colcon build --symlink-install --packages-select tron_description tron_sim_pkg tron_handeye_pkg \
  --cmake-args -DPython3_EXECUTABLE=/usr/bin/python3

conda activate locateanything   # pyk4a、websocket
pip install websocket-client    # 若尚未安装

mkdir -p ~/eagle/Embodied/calibration/handeye
```

需 **libk4a1.4**（Azure Kinect SDK）与 USB3 连接。

---

## 4. 标定流程

完整分终端启动、参数与环境变量见 **[TRON_HANDEYE_BRINGUP.md](TRON_HANDEYE_BRINGUP.md)**。

### 终端 1 — Bringup（脚本内自动 `conda activate locateanything`）

```bash
cd ~/eagle/Embodied
SENSOR_SN=你的序列号 bash tool/tron_handeye_bringup.sh
# 参数见 ros_ws/src/tron_handeye_pkg/config/tron_handeye.yaml
```

发布：

| 话题 | 来源 |
|------|------|
| `/rgb/image_raw` | `kinect_pyk4a_publisher` |
| `/rgb/camera_info` | 同上 |
| `/aruco_single/pose` | handeye_camera |
| `/end_pose` | TRON2 只读 TCP |

### 终端 2 — 采集

```bash
cd ~/eagle/Embodied
bash tool/tron_handeye_calibrate.sh
```

Enter 采样，**q** 保存到 `Embodied/calibration/handeye/`。

### 自检

```bash
ros2 topic hz /rgb/image_raw
ros2 topic echo /end_pose --once
ros2 topic echo /aruco_single/pose --once
```

---

## 5. 标定结果 → TF

```bash
bash tool/tron_handeye_apply_tf.sh
# 或指定 JSON
bash tool/tron_handeye_apply_tf.sh calibration/handeye/.../xxx_calibration.json
```

---

## 6. 脚本与节点

| 脚本 | 作用 |
|------|------|
| `tool/tron_handeye_bringup.sh` | pyk4a + ArUco + 只读 TCP |
| `tool/tron_handeye_calibrate.sh` | 交互标定 |
| `tool/tron_handeye_apply_tf.sh` | 加载 JSON → 静态 TF |

**Bringup 详细说明**：[TRON_HANDEYE_BRINGUP.md](TRON_HANDEYE_BRINGUP.md)

| 节点 | 作用 |
|------|------|
| `kinect_pyk4a_publisher` | libk4a 彩色流 |
| `tron_tcp_pose_publisher` | `/end_pose` |
| `tron_handeye_static_tf` | 标定 JSON → TF |

相关：[TRON2.md](TRON2.md) · [TRON_SIM.md](TRON_SIM.md)
