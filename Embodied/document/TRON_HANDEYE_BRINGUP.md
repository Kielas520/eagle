# TRON2 手眼标定 Bringup 指南

> **全量脚本索引**（含 YOLO、VLM、ROS、TRON2 等）见 **[BRINGUP.md](BRINGUP.md)**。  
> 本文仅展开 **手眼标定** 相关脚本的详细启动方式。

标定原理与坐标系约定见 [TRON_HANDEYE.md](TRON_HANDEYE.md)。

---

## 1. 数据流概览

```
Kinect (pyk4a)          ArUco 标定板 @ 右臂 TCP
      │                          │
      ▼                          ▼
/rgb/image_raw          tron_tcp_pose_publisher
/rgb/camera_info                 │
      │                          ▼
      └────► handeye_camera ──► /aruco_single/pose
                    │                  │
                    └──────► handeye_calibration_node ◄── /end_pose
                                      │
                                      ▼
                         Embodied/calibration/handeye/*.json
                                      │
                                      ▼
                         tron_handeye_static_tf → base_Link → rgb_camera_link
```

**安全约定**：手眼标定全程 **只读** 真机关节（WebSocket `request_get_joint_state`），**不发送** 运动或夹爪指令。

---

## 2. 脚本一览

| 脚本 | 路径 | 作用 | 何时运行 |
|------|------|------|----------|
| 依赖安装 | `~/eagle/ros_ws/scripts/install_handeye_deps.sh` | ROS apt 源、opencv、tf-transformations 等 | 新机/新环境 **一次** |
| **Bringup** | `Embodied/tool/tron_handeye_bringup.sh` | Kinect + ArUco + 只读 TCP | 标定 **终端 1**（常驻） |
| **采集** | `Embodied/tool/tron_handeye_calibrate.sh` | 交互采样、求解、保存 JSON | 标定 **终端 2** |
| **加载 TF** | `Embodied/tool/tron_handeye_apply_tf.sh` | 从 JSON 发布静态 TF | 标定完成后 / 对接感知前 |
| 环境模块 | `Embodied/tool/_handeye_env.sh` | 被上述脚本 `source`，**勿直接执行** | — |

标定结果目录：`~/eagle/Embodied/calibration/handeye/YYYY-MM-DD/HH-MM-SS_calibration.json`

---

## 3. 一次性准备

### 3.1 安装系统与 ROS 依赖

```bash
bash ~/eagle/ros_ws/scripts/install_handeye_deps.sh
```

安装内容：ROS Humble apt 源（默认 USTC 镜像）、`python3-opencv`、`ros-humble-tf-transformations`、`ros-humble-cv-bridge` 等。

Kinect 使用 **pyk4a / libk4a**，**不需要** Azure Kinect ROS 驱动。

### 3.2 编译 handeye_calibration（外部工作空间）

```bash
cd ~/handeye_calibration
colcon build --symlink-install
```

提供 `handeye_calibration_node` 与 `handeye_camera`（ArUco）包。

### 3.3 编译 Eagle ROS 包

```bash
bash --noprofile --norc -c '
  source /opt/ros/humble/setup.bash
  cd ~/eagle/ros_ws
  colcon build --symlink-install \
    --packages-select tron_description tron_sim_pkg tron_handeye_pkg \
    --cmake-args -DPython3_EXECUTABLE=/usr/bin/python3
'
```

### 3.4 Conda 与 Kinect

```bash
conda activate locateanything
pip install websocket-client   # 若尚未安装
python -c "import pyk4a; print('pyk4a OK')"
```

| 项 | 要求 |
|----|------|
| Kinect SDK | **libk4a 1.4**（系统库 `/usr/lib/x86_64-linux-gnu/libk4a1.4`） |
| Kinect 连接 | USB 3.0 + 独立供电 |
| Conda 环境 | `locateanything`（bringup / calibrate 脚本内自动 activate） |
| 真机网络 | 默认 IP `10.192.1.2`，accid `DACH_TRON2A_130` |

```bash
mkdir -p ~/eagle/Embodied/calibration/handeye
```

---

## 4. 标定流程（推荐：两个终端）

工作目录统一为 **`~/eagle/Embodied`**。

### 终端 1 — Bringup（先启动，保持运行）

```bash
cd ~/eagle/Embodied
bash tool/tron_handeye_bringup.sh
```

**常用带参数启动：**

```bash
# 指定 Kinect 序列号与 ArUco 尺寸（米）
SENSOR_SN=000030413612 bash tool/tron_handeye_bringup.sh markerSize:=0.10 markerId:=0

# 通过环境变量覆盖真机地址（等价于 launch 参数）
ROBOT_IP=10.192.1.2 ACCID=DACH_TRON2A_130 bash tool/tron_handeye_bringup.sh
```

**脚本行为：**

1. `conda activate locateanything`
2. `source` ROS + `handeye_calibration` + `eagle/ros_ws`
3. 检查 pyk4a / cv2 / websocket / rclpy / tf_transformations
4. 启动 `ros2 launch tron_handeye_pkg tron_handeye_bringup.launch.py`

**Kinect / ArUco 节点** 通过 launch 的 `conda_python` 前缀启动（避免系统 Python 缺 pyk4a、OpenCV 4.5 无 `ArucoDetector`）。

**Bringup 启动的 ROS 节点：**

| 节点 | 包 | 发布/订阅 |
|------|-----|-----------|
| `kinect_pyk4a_publisher` | tron_handeye_pkg | `/rgb/image_raw`、`/rgb/camera_info` |
| `opencv_aruco_pose_node` | handeye_camera | `/aruco_single/pose` |
| `tron_tcp_pose_publisher` | tron_handeye_pkg | `/end_pose`（`base_Link`） |

**Bringup 可透传 launch 参数**（写在命令末尾）：

| 参数 | 默认值 | 说明 |
|------|--------|------|
| Kinect 序列号 | 环境变量 `SENSOR_SN`（默认 `000030413612`） | 含前导零，**勿**用 `sensor_sn:=` launch 参数 |
| `robot_ip` | `10.192.1.2` | 真机 IP；环境变量 `ROBOT_IP` |
| `accid` | `DACH_TRON2A_130` | WebSocket accid；环境变量 `ACCID` |
| `markerSize` | `0.10` | ArUco 边长（米） |
| `markerId` | `0` | ArUco ID |
| `dictionary` | `DICT_4X4_1000` | OpenCV 字典 |
| `fps` | `5` | Kinect 彩色帧率 |
| `color_resolution` | `720P` | `720P` / `1080P` / `1440P` / `1536P` |
| `arm` | `right` | TCP 臂：`right` → `grasper_base_R_Link` |
| `tcp_source` | `ws` | `ws`=关节+URDF FK → `grasper_base_*`（**手眼标定推荐**）；`sdk_pose`=SDK `get_move_pose`（同姿态，原点沿工具 -Z 偏移 ~131 mm，**不**等于 grasper） |
| `tcp_rate_hz` | `10.0` | `/end_pose` 发布频率 |
| `publish_calib_tf` | `false` | 是否在 bringup 同时加载已有 JSON TF |
| `calibration_json` | `""` | 配合 `publish_calib_tf:=true` 使用 |
| `publish_eagle_bridge` | `false` | 是否发布 Eagle 光学帧桥接 TF |

示例：使用 SDK 直接读末端位姿：

```bash
bash tool/tron_handeye_bringup.sh tcp_source:=sdk_pose
```

**对比 FK 与 SDK TCP（标定前建议跑一次）：**

```bash
bash tool/compare_tcp_pose.sh --once          # 单次
bash tool/compare_tcp_pose.sh --arm right --loop --interval 2
```

**实测结论（2026-07-09，DACH_TRON2A_130）：**

| 项 | FK (`grasper_base_*`) | SDK (`get_move_pose`) |
|----|----------------------|------------------------|
| 姿态 | 一致 | 一致（Δangle ≈ 0°） |
| 位置 | grasper 原点 | 沿 grasper 工具 **-Z 偏移 ~131.3 mm** 的平行坐标系 |
| 手眼标定 | **应用此源**（ArUco 贴在 grasper 上） | 需 +131 mm 工具 Z 补偿后才等价，否则直接用会引入 ~13 cm 误差 |

示例：bringup 同时加载已有标定 TF：

```bash
bash tool/tron_handeye_bringup.sh \
  publish_calib_tf:=true \
  calibration_json:=/home/bbncf305/eagle/Embodied/calibration/handeye/2026-07-09/12-00-00_calibration.json
```

---

### 终端 2 — 交互采集（bringup 就绪后）

```bash
cd ~/eagle/Embodied
bash tool/tron_handeye_calibrate.sh
```

**脚本行为：**

1. `conda activate locateanything`
2. `source` 同上 ROS 环境
3. 运行 `handeye_calibration_node`（`eye_to_hand` 模式）
4. 结果写入 `Embodied/calibration/handeye/`

**交互按键：**

| 键 | 作用 |
|----|------|
| Enter | 采集当前一组（相机 ArUco 位姿 + 机器人 TCP 位姿） |
| d | 撤销上一组 |
| q | 求解并保存 JSON（至少 12 组，见 `MIN_NUM`） |

**环境变量：**

| 变量 | 默认值 | 说明 |
|------|--------|------|
| `MIN_NUM` | `12` | 最少采样组数 |

**可透传 ros-args**（追加在命令末尾）：

```bash
bash tool/tron_handeye_calibrate.sh -p max_num:=20
```

**操作提示：**

- ArUco 板固定在 **右臂 TCP**（`grasper_base_R_Link`）
- Kinect 固定于传送带上方，视野覆盖工作区
- **手动拖动** TRON2 到不同姿态（脚本不发运动指令），每姿态按 Enter 采样

---

### 标定完成后 — 加载静态 TF

**自动使用最新 JSON：**

```bash
cd ~/eagle/Embodied
bash tool/tron_handeye_apply_tf.sh
```

**指定 JSON 文件：**

```bash
bash tool/tron_handeye_apply_tf.sh calibration/handeye/2026-07-09/12-00-00_calibration.json
```

**对接 Eagle 感知栈（发布 REP-103 光学帧桥接）：**

```bash
PUBLISH_EAGLE_BRIDGE=true bash tool/tron_handeye_apply_tf.sh
```

**脚本行为：**

1. 查找或使用指定 `*_calibration.json`
2. `conda deactivate`（静态 TF 节点无需 pyk4a）
3. 启动 `tron_handeye_static_tf.launch.py`
4. 发布 **`base_Link` → `rgb_camera_link`**

此脚本为 **常驻进程**；关闭终端即停止 TF 发布。

---

## 5. 自检命令

Bringup 运行后在 **第三个终端** 检查（需 `source ~/eagle/ros_ws/setup_eagle_ros.sh`）：

```bash
# 图像是否在发
ros2 topic hz /rgb/image_raw

# 相机内参
ros2 topic echo /rgb/camera_info --once

# 机器人 TCP（base_Link 下 PoseStamped）
ros2 topic echo /end_pose --once

# ArUco 在相机系下的位姿
ros2 topic echo /aruco_single/pose --once

# TF 树（apply_tf 之后）
ros2 run tf2_tools view_frames
```

标定 JSON 验证（需 handeye_calibration 已编译）：

```bash
JSON=$(find ~/eagle/Embodied/calibration/handeye -name '*_calibration.json' | sort | tail -1)
ros2 run handeye_calibration verify_handeye_json "$JSON" --from-aruco
```

---

## 6. 等价 ros2 命令（不用 shell 脚本时）

**Bringup：**

```bash
source ~/miniconda3/etc/profile.d/conda.sh && conda activate locateanything
source /opt/ros/humble/setup.bash
source ~/eagle/ros_ws/setup_eagle_ros.sh
source ~/handeye_calibration/install/setup.bash

ros2 launch tron_handeye_pkg tron_handeye_bringup.launch.py \
SENSOR_SN=000030413612 bash tool/tron_handeye_bringup.sh markerSize:=0.10
```

**采集：**

```bash
ros2 run handeye_calibration handeye_calibration_node --ros-args \
  -p mode:=eye_to_hand \
  -p min_num:=12 \
  -p robot_topic:=/end_pose \
  -p marker_topic:=/aruco_single/pose \
  -p result_save_path:=$HOME/eagle/Embodied/calibration/handeye
```

**静态 TF：**

```bash
ros2 launch tron_handeye_pkg tron_handeye_static_tf.launch.py \
  calibration_json:=/home/bbncf305/eagle/Embodied/calibration/handeye/YYYY-MM-DD/xxx_calibration.json \
  publish_eagle_bridge:=false
```

---

## 7. 环境变量汇总

| 变量 | 适用脚本 | 默认值 | 说明 |
|------|----------|--------|------|
| `ROBOT_IP` | bringup | `10.192.1.2` | TRON2 IP |
| `ACCID` | bringup | `DACH_TRON2A_130` | WebSocket 账号 |
| `SENSOR_SN` | bringup | `000030413612` | Kinect 序列号 |
| `ROBOT_TYPE` | bringup | `DACH_TRON2A` | URDF / FK 机型 |
| `MIN_NUM` | calibrate | `12` | 最少采样数 |
| `PUBLISH_EAGLE_BRIDGE` | apply_tf | `false` | Eagle 光学帧桥接 |
| `HANDEYE_WS` | _handeye_env | `~/handeye_calibration` | 外部标定工作空间路径 |

---

## 8. 常见问题

| 现象 | 处理 |
|------|------|
| `缺少 pyk4a` | `conda activate locateanything`，确认 pyk4a 已装 |
| `未检测到 Kinect` | 检查 USB3、供电、`SENSOR_SN=完整序列号` |
| `/end_pose` 无数据 | 确认已连真机热点、IP/accid 正确、`websocket-client` 已装 |
| `/aruco_single/pose` 无数据 | 检查 marker 尺寸/ID、光照、ArUco 是否在视野内 |
| `handeye_camera 未找到` | 编译 `~/handeye_calibration` 并 source |
| `AMENT_TRACE_SETUP_FILES` 报错 | 脚本已 `set +u`，勿在 source ROS 前 `set -u` |
| conda 与 ROS 冲突 | bringup/calibrate 用 conda；apply_tf 会自动 deactivate |

---

## 9. 相关 TRON 工具脚本（非手眼标定）

以下脚本同在 `Embodied/tool/`，与标定 **独立**，按需使用：

| 脚本 | 启动示例 | 说明 |
|------|----------|------|
| `read_joints.sh` | `bash tool/read_joints.sh` | 只读关节角（默认 WebSocket） |
| `read_gripper.sh` | `bash tool/read_gripper.sh` | 只读夹爪状态 |
| `test_gripper.sh` | `bash tool/test_gripper.sh --action open --yes` | **会驱动夹爪**，慎用 |
| `mirror_real_to_sim.sh` | `bash tool/mirror_real_to_sim.sh --mode joints` | 真机 → RViz 镜像，见 [TRON_SIM.md](TRON_SIM.md) |

---

## 10. 相关文档

- [TRON_HANDEYE.md](TRON_HANDEYE.md) — 标定原理、坐标系
- [calibration/handeye/README.md](../calibration/handeye/README.md) — 结果目录结构
- [TRON_SIM.md](TRON_SIM.md) — RViz 仿真与真机镜像
- [SCRIPTS.md](SCRIPTS.md) — Eagle 感知与 Kinect 检测脚本
