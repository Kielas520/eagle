# TRON2 手眼标定 Bringup 指南

> **全量脚本索引**（含 YOLO、VLM、ROS、TRON2 等）见 **[BRINGUP.md](BRINGUP.md)**。  
> 本文仅展开 **手眼标定** 相关脚本的详细启动方式。

标定原理与坐标系约定见 [TRON_HANDEYE.md](TRON_HANDEYE.md)。

---

## 标定操作手册（快速上手）

**场景**：Kinect 固定在传送带上方俯视；**DICT_4X4_1000** ArUco 板固定在 **右臂 TCP**（`grasper_base_R_Link`）。标定 **`base_Link` ↔ `rgb_camera_link`**（眼在手外 `eye_to_hand`）。

**栈**：`azure_kinect_ros_driver`（内参 + TF）+ `handeye_camera/opencv_aruco_pose_node` + `handeye_calibration_node`。

### 第 0 步 — 一次性环境（新机只做一次）

```bash
bash ~/eagle/ros_ws/scripts/install_handeye_deps.sh
bash ~/eagle/ros_ws/scripts/install_kinect_ros_driver.sh   # 已装可跳过

cd ~/handeye_calibration && colcon build --symlink-install

cd ~/eagle/ros_ws
colcon build --symlink-install \
  --packages-select tron_description tron_sim_pkg tron_handeye_pkg \
  --cmake-args -DPython3_EXECUTABLE=/usr/bin/python3

conda activate locateanything
pip install websocket-client opencv-python
python -c "import cv2; import cv2.aruco as a; assert hasattr(a,'ArucoDetector')"
mkdir -p ~/eagle/Embodied/calibration/handeye
```

### 第 1 步 — 标定前检查（每次标定前）

| 检查项 | 做法 |
|--------|------|
| ArUco 尺寸 | 用尺量 **黑色边框边长**（米），写入 yaml 的 `opencv_aruco_pose_node.marker_size`（当前默认 **0.10**） |
| 安装位置 | 板贴在 **右臂 grasper** 上；yaml 中 `tron_tcp_pose_publisher.arm: right`、`source: ws` |
| Kinect | USB 3.0 + 供电；记下序列号 → 环境变量 `SENSOR_SN`（含前导零） |
| 真机 | 连 TRON2 热点；默认 `robot_ip: 10.192.1.2`、`accid: DACH_TRON2A_130` |
| TCP 源 | 标定前建议：`bash tool/compare_tcp_pose.sh --arm right --once`（确认 FK 与安装一致） |

编辑参数文件（改完需 **重启 bringup**）：

```text
~/eagle/ros_ws/src/tron_handeye_pkg/config/tron_handeye.yaml
```

### 第 2 步 — 终端 1：Bringup（常驻）

```bash
cd ~/eagle/Embodied
SENSOR_SN=000030413612 bash tool/tron_handeye_bringup.sh
```

正常时应看到：`camera_base`、`opencv_aruco_pose_node`、`tron_tcp_pose_publisher` 均在运行。

**可选预览**（另开终端，`source ~/eagle/ros_ws/setup_eagle_ros.sh` 后）：

```bash
ros2 run rqt_image_view rqt_image_view /aruco_single/result   # ArUco 检测叠加
```

### 第 3 步 — 终端 2（或 3）：自检话题

```bash
source ~/eagle/ros_ws/setup_eagle_ros.sh
ros2 topic hz /rgb/image_raw                    # 应有 ~5 Hz（fps=5）
ros2 topic echo /rgb/camera_info --once           # 应有 K 矩阵
ros2 topic echo /end_pose --once                  # 拖动机械臂后应有变化
ros2 topic echo /aruco_single/pose --once         # 板在视野内时应有数据
```

四项都正常后再进入采集。若 `/aruco_single/pose` 无数据：查光照、`marker_size`、板是否在视野内、距离是否过近（建议 **0.35–0.55 m**）。

### 第 4 步 — 终端 2：交互采集

```bash
cd ~/eagle/Embodied
bash tool/tron_handeye_calibrate.sh
```

| 键 | 作用 |
|----|------|
| **Enter** | 采集当前一组（相机 ArUco 位姿 + 机器人 TCP 位姿） |
| **d** | 撤销上一组 |
| **q** | 求解并保存 JSON（至少 **12** 组，见 yaml `handeye_calibration.min_num`） |

**采样要点**（全程 **手动拖动** 机械臂，脚本 **不发运动指令**）：

1. 每组：板清晰、无运动模糊，终端打印 robot/marker 的 xyz 合理后再按 Enter。
2. 姿态要 **多样**：不同高度、左右、俯仰、距离；避免连续两组几乎相同。
3. 建议 **15–25 组**；近距 ArUco 不稳时可把 yaml 里 `azure_kinect.color_resolution` 改为 `720P` 后重启 bringup。
4. 采够后按 **q**，结果写入：

```text
~/eagle/Embodied/calibration/handeye/YYYY-MM-DD/YYYY-MM-DD_HH-MM-SS_calibration.json
```

### 第 5 步 — 验证标定

**命令行验标**（bringup 仍在跑、ArUco 在视野内）：

```bash
JSON=~/eagle/Embodied/calibration/handeye/2026-07-10/2026-07-10_15-17-33_calibration.json
source ~/handeye_calibration/install/setup.bash
ros2 run handeye_calibration verify_handeye_json "$JSON" --from-aruco
```

**RViz + YOLO 3D**（见下文 §4.9）：三终端启动 `kinect_live_3d_viz` + `detect_kinect_live_yolo_3d.py --ros`，看检测点与实物是否对齐。

### 第 6 步 — 使用标定结果

| 用途 | 命令 |
|------|------|
| 仅发布 TF | `bash tool/tron_handeye_apply_tf.sh [path/to.json]` |
| RViz 感知验证 | `ros2 launch eagle_bringup kinect_live_3d_viz.launch.py calibration_json:=...` |
| bringup 内带 TF | yaml 设 `tron_handeye_bringup.publish_calib_tf: true` + `calibration_json` |

> `kinect_live_3d_viz` 与 `tron_handeye_apply_tf.sh` **勿同时运行**（重复 TF）。

---

## 1. 数据流概览

```
Azure Kinect ROS 驱动     ArUco 标定板 @ 右臂 TCP
（URDF + camera_info）              │
      │                          ▼
      ▼                  tron_tcp_pose_publisher
/rgb/image_raw                   │
/rgb/camera_info                 ▼
      │                    /end_pose
      └────► opencv_aruco_pose_node ──► /aruco_single/pose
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
| **加载 TF** | `Embodied/tool/tron_handeye_apply_tf.sh` | 从 JSON 发布静态 TF（**仅单独要 TF 时**） | 不用 `kinect_live_3d_viz` 的感知/RViz 场景 |
| **RViz 验证** | `ros2 launch eagle_bringup kinect_live_3d_viz.launch.py` | RViz + 手眼 TF + 视锥 + 物体 Marker | 标定完成后验结果（§4.9） |
| 环境模块 | `Embodied/tool/_handeye_env.sh` | 被上述脚本 `source`，**勿直接执行** | — |

标定结果目录：`~/eagle/Embodied/calibration/handeye/YYYY-MM-DD/HH-MM-SS_calibration.json`

---

## 3. 一次性准备

### 3.1 安装系统与 ROS 依赖

```bash
bash ~/eagle/ros_ws/scripts/install_handeye_deps.sh
```

安装内容：ROS Humble apt 源（默认 USTC 镜像）、`python3-opencv`、`ros-humble-tf-transformations`、`ros-humble-cv-bridge` 等。

Kinect 使用 **azure_kinect_ros_driver**（驱动 + URDF 发布 `/rgb/camera_info` 与相机 TF）：

```bash
bash ~/eagle/ros_ws/scripts/install_kinect_ros_driver.sh
```

需已安装 Azure Kinect Sensor SDK（`libk4a1.4`）。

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

### 3.4 Conda 与 ArUco

```bash
conda activate locateanything
pip install websocket-client opencv-python   # 若尚未安装
python -c "import cv2; import cv2.aruco as a; assert hasattr(a,'ArucoDetector'); print('opencv OK')"
```

| 项 | 要求 |
|----|------|
| Kinect SDK | **libk4a 1.4** + **azure_kinect_ros_driver**（已编译并 source） |
| Kinect 连接 | USB 3.0 + 独立供电 |
| Conda 环境 | `locateanything`（仅 **opencv_aruco_pose_node** 需要 OpenCV>=4.7） |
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
SENSOR_SN=000030413612 bash tool/tron_handeye_bringup.sh

# 通过环境变量覆盖真机地址（等价于 launch 参数）
ROBOT_IP=10.192.1.2 ACCID=DACH_TRON2A_130 bash tool/tron_handeye_bringup.sh
```

**脚本行为：**

1. `source` ROS + `azure_kinect_ros_driver` + `handeye_calibration` + `eagle/ros_ws`
2. 检查 azure 驱动 / OpenCV ArucoDetector / websocket / rclpy / tf_transformations
3. 启动 `ros2 launch tron_handeye_pkg tron_handeye_bringup.launch.py`

**opencv_aruco_pose_node** 通过 launch 的 `conda_python` 前缀启动（系统 OpenCV 4.5 无 `ArucoDetector`）；Kinect 驱动与 TCP 使用系统 ROS Python。

**Bringup 启动的 ROS 节点：**

| 节点 | 包 | 发布/订阅 |
|------|-----|-----------|
| `camera_base` + `robot_state_publisher` | azure_kinect_ros_driver + URDF | `/rgb/image_raw`、`/rgb/camera_info`、相机 TF |
| `opencv_aruco_pose_node` | handeye_camera | `/aruco_single/pose` |
| `tron_tcp_pose_publisher` | tron_handeye_pkg | `/end_pose`（`base_Link`） |

**所有可配置参数（除 Kinect 序列号）统一在 YAML 中修改：**

```text
ros_ws/src/tron_handeye_pkg/config/tron_handeye.yaml
```

编译安装后路径：`$(ros2 pkg prefix tron_handeye_pkg)/share/tron_handeye_pkg/config/tron_handeye.yaml`

默认值对齐 `~/handeye_calibration`（`fps=5`、`color_resolution=1536P`、`min_num=12` 等）。当前 Eagle 默认 `marker_size=0.10`（须与实物一致）。TRON2 专有的 `robot_ip` / `accid` / `arm` 也在同一文件。

| 配置块 | 对应节点/脚本 |
|--------|----------------|
| `tron_handeye_bringup` | bringup launch 开关（`publish_calib_tf` 等） |
| `azure_kinect` | Kinect 帧率、分辨率（序列号用 `SENSOR_SN`） |
| `opencv_aruco_pose_node` | ArUco ID、边长、字典、话题 |
| `tron_tcp_pose_publisher` | TCP 来源、臂、WebSocket |
| `tron_handeye_static_tf` | 加载 JSON、Eagle 桥接 |
| `handeye_calibration` | 标定采集（`tron_handeye_calibrate.sh`） |

**Kinect 序列号**：仅环境变量 `SENSOR_SN`（含前导零），**不在 yaml 中配置**。

**使用自定义 yaml：**

```bash
export TRON_HANDEYE_CONFIG=/path/to/my_handeye.yaml
bash tool/tron_handeye_bringup.sh
bash tool/tron_handeye_calibrate.sh
bash tool/tron_handeye_apply_tf.sh
```

**常用修改示例（编辑 yaml 后重启 bringup）：**

```yaml
opencv_aruco_pose_node:
  ros__parameters:
    marker_id: 0
    marker_size: 0.10        # 黑色边框边长（米），须与实物一致

tron_tcp_pose_publisher:
  ros__parameters:
    source: ws                # 手眼标定推荐 ws；sdk_pose 见下文对比
    arm: right
    robot_ip: "10.192.1.2"
    accid: "DACH_TRON2A_130"

handeye_calibration:
  ros__parameters:
    min_num: 12
```

bringup 同时加载已有标定 TF（改 yaml 中 `tron_handeye_bringup`）：

```yaml
tron_handeye_bringup:
  ros__parameters:
    publish_calib_tf: true
    calibration_json: "/home/bbncf305/eagle/Embodied/calibration/handeye/YYYY-MM-DD/xxx_calibration.json"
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

示例：bringup 同时加载已有标定 TF：见上文 yaml `tron_handeye_bringup.publish_calib_tf`。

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
| q | 求解并保存 JSON（至少 `handeye_calibration.min_num` 组，默认 12） |

**标定参数**：编辑 `config/tron_handeye.yaml` 中 `handeye_calibration` 块（`min_num` 等）。`result_save_path` 由脚本固定为 `Embodied/calibration/handeye/`。

**可透传 ros-args**（追加在命令末尾，覆盖 yaml）：

```bash
bash tool/tron_handeye_calibrate.sh -p min_num:=15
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
2. `conda deactivate`（静态 TF 节点无需 conda OpenCV）
3. 启动 `tron_handeye_static_tf.launch.py`
4. 发布 **`base_Link` → `rgb_camera_link`**

此脚本为 **常驻进程**；关闭终端即停止 TF 发布。

> 若使用 **`kinect_live_3d_viz.launch.py`**（§4.9），launch 内已发布相同 TF，**勿与 apply_tf 同时运行**。

---

## 4.9 标定结果验证 — RViz + YOLO 3D（三终端）

在 `base_Link` 下查看检测点、相机视锥与（可选）真机模型是否一致。  
**前提**：已完成 §4 采集并得到 `Embodied/calibration/handeye/.../*_calibration.json`。

**终端 1 — RViz + 手眼 TF（自动找最新 JSON）：**

```bash
source ~/eagle/ros_ws/setup_eagle_ros.sh
ros2 launch eagle_bringup kinect_live_3d_viz.launch.py
```

或指定 JSON：

```bash
ros2 launch eagle_bringup kinect_live_3d_viz.launch.py \
  calibration_json:=/home/bbncf305/eagle/Embodied/calibration/handeye/2026-07-10/2026-07-10_11-16-14_calibration.json
```

**终端 2 — YOLO 3D 感知：**

```bash
conda activate locateanything
source ~/eagle/ros_ws/setup_eagle_ros.sh
cd ~/eagle/Embodied
python run/detect_kinect_live_yolo_3d.py --ros
```

**终端 3（可选）— 真机 URDF 镜像进 RViz：**

```bash
cd ~/eagle/Embodied
bash tool/mirror_real_to_sim.sh --mode joints
```

**RViz 设置（launch 已预载 `eagle_3d.rviz`）：**

| 项 | 值 |
|----|-----|
| Fixed Frame | `base_Link` |
| TF | `base_Link`、`rgb_camera_link`、`camera_color_optical_frame` |
| CameraFov | `/eagle/camera_fov_markers`（梯形视锥） |
| ObjectPoseMarkers | `/eagle/object_pose_markers` |
| DebugImage | `/eagle/debug_image` |

**TF 链：**

```text
base_Link → rgb_camera_link → camera_color_optical_frame
```

**自检：**

```bash
ros2 run tf2_ros tf2_echo base_Link camera_color_optical_frame
ros2 topic hz /eagle/object_pose
```

ArUco 验标定（需 bringup 仍在跑）：`ros2 run handeye_calibration verify_handeye_json "$JSON" --from-aruco`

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
source /opt/ros/humble/setup.bash
source ~/Azure_Kinect_ROS_Driver/install/setup.bash
source ~/handeye_calibration/install/setup.bash
source ~/eagle/ros_ws/setup_eagle_ros.sh

export SENSOR_SN=000030413612
export HANDEYE_CONDA_PYTHON=~/miniconda3/envs/locateanything/bin/python

ros2 launch tron_handeye_pkg tron_handeye_bringup.launch.py \
  conda_python:="$HANDEYE_CONDA_PYTHON"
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
| `SENSOR_SN` | bringup | `000030413612` | Kinect 序列号（**唯一不在 yaml 中的参数**） |
| `AZURE_KINECT_WS` | _handeye_env | `~/Azure_Kinect_ROS_Driver` | Kinect ROS 驱动工作空间 |
| `HANDEYE_CONDA_PYTHON` | bringup | `~/miniconda3/envs/locateanything/bin/python` | ArUco 节点用的 Python（OpenCV>=4.7） |
| `TRON_HANDEYE_CONFIG` | 全部 | 包内 `tron_handeye.yaml` | 自定义参数文件路径 |
| `PUBLISH_EAGLE_BRIDGE` | apply_tf | （用 yaml） | 设 `true`/`false` 时覆盖 yaml 桥接开关 |
| `HANDEYE_WS` | _handeye_env | `~/handeye_calibration` | 外部标定工作空间路径 |

其余参数（`robot_ip`、`marker_size`、`min_num` 等）见 **`config/tron_handeye.yaml`**。

---

## 8. 常见问题

| 现象 | 处理 |
|------|------|
| `未找到 azure_kinect_ros_driver` | `bash ~/eagle/ros_ws/scripts/install_kinect_ros_driver.sh` 并 source |
| `ArucoDetector` 报错 | `conda activate locateanything && pip install opencv-python` |
| 曾用 pyk4a 时 ArUco/位姿不稳 | 见 [logs/2026-07-10_pyk4a_vs_azure_ros_driver.log](../calibration/handeye/logs/2026-07-10_pyk4a_vs_azure_ros_driver.log)（畸变模型 plumb_bob vs rational_polynomial） |
| `未检测到 Kinect` | 检查 USB3、供电、`SENSOR_SN=完整序列号` |
| `/end_pose` 无数据 | 确认已连真机热点、IP/accid 正确、`websocket-client` 已装 |
| `/aruco_single/pose` 无数据 | 检查 marker 尺寸/ID、光照、ArUco 是否在视野内 |
| `/aruco_single/pose` 坐标乱飘 / 误识别键盘等 | ① `marker_size` 与实物一致；② 调高 `min_marker_area_px`（如 2000）；③ 降低 `error_correction_rate`（如 0.1）；④ `draw_all_markers: false`；⑤ 尽量让键盘/其它方块纹理不在视野内；⑥ 已启用连续帧确认与跳变拒绝 |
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
