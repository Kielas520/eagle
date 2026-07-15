# Embodied 全量 Bringup 指南

本文汇总 **Embodied 目录下全部已实现脚本** 的启动方式，包括 Kinect 感知、LocateAnything VLM、YOLO、ROS2 可视化、远程推理服务、TRON2 真机工具与手眼标定。

**通用约定：**

| 项 | 值 |
|----|-----|
| 工作目录 | `~/eagle/Embodied`（除 ROS launch 外，均在 Embodied 下执行） |
| Conda 环境 | `locateanything` |
| Kinect | Azure Kinect DK + **libk4a / pyk4a**（不用 Azure ROS 驱动） |
| 模型目录 | `/home/bbncf305/models/LocateAnything-3B`、`/home/bbncf305/models/yolo/` |
| Kinect 序列号 | 感知脚本默认 `000030413612`；手眼标定默认 `000030413612`（按设备修改） |

参数调优与性能说明见 [SCRIPTS.md](SCRIPTS.md)；ROS Topic 架构见 [ROS_DEPLOY.md](ROS_DEPLOY.md)。

---

## 1. 一次性环境准备

```bash
conda activate locateanything
cd ~/eagle/Embodied
```

### 1.1 感知 / Kinect（Embodied）

| 步骤 | 命令 |
|------|------|
| 基础依赖 | 已在 `locateanything` conda 内（PyTorch、pyk4a、opencv 等） |
| YOLO 跟踪依赖 | `pip install -r requirements-yolo-track.txt` |
| TRON2 只读工具 | `pip install -r requirements-tron2.txt` |
| 下载 YOLO 权重 | `python tool/download_yolo_weights.py` |

### 1.2 ROS2 工作空间

```bash
bash ~/eagle/ros_ws/scripts/check_env.sh          # 环境检查
bash ~/eagle/ros_ws/scripts/install_deps.sh     # 首次安装 ROS 依赖

cd ~/eagle/ros_ws
source /opt/ros/humble/setup.bash
colcon build --symlink-install \
  --cmake-args -DPython3_EXECUTABLE=/usr/bin/python3
source ~/eagle/ros_ws/setup_eagle_ros.sh
```

手眼标定额外依赖：`install_handeye_deps.sh`、`install_kinect_ros_driver.sh`，并编译 `~/handeye_calibration`。

---

## 2. 脚本总览

### 2.1 `run/` — 实时 Kinect 入口

| 脚本 | 用途 | 启动命令 |
|------|------|----------|
| `detect_kinect_live.py` | VLM + OSTrack 实时 2D | `python run/detect_kinect_live.py` |
| `detect_kinect_live_3d.py` | VLM + OSTrack + 深度 3D | `python run/detect_kinect_live_3d.py` |
| `detect_kinect_live_3d.py --ros` | 同上 + 发布 `/eagle/*` | 见 [§4.6](#46-ros2--rviz-3d-可视化) |
| `detect_kinect_live_yolo.py` | YOLO + ByteTrack/DeepSORT 2D | `python run/detect_kinect_live_yolo.py` |
| `detect_kinect_live_yolo_3d.py` | YOLO + 跟踪 + 深度 3D | `python run/detect_kinect_live_yolo_3d.py` |
| `detect_kinect_live_yolo_3d.py --ros` | 同上 + ROS 发布 | 见 [§4.6](#46-ros2--rviz-3d-可视化) |

> `run/*.py` 参数在 **文件顶部「用户配置」** 修改，保存后直接运行（3d 脚本额外支持 `--ros`）。

### 2.2 `tool/` — 工具与 TRON2

| 脚本 | 用途 | 启动命令 |
|------|------|----------|
| `detect_by_text.py` | 单图 + 文字检测 | `python tool/detect_by_text.py` |
| `detect_video.py` | MP4 离线逐帧检测 | `python tool/detect_video.py --video ... --text ...` |
| `record_kinect.py` | Kinect 录制 MP4 | `python tool/record_kinect.py` |
| `export_video_frames.py` | MP4 抽帧（YOLO 标注） | `python tool/export_video_frames.py --video ...` |
| `download_yolo_weights.py` | 下载 YOLO 官方权重 | `python tool/download_yolo_weights.py` |
| `locateanything_server.py` | VLM HTTP 服务 | `python tool/locateanything_server.py` |
| `train_yolo_mouse.sh` | YOLO 微调训练 | `bash tool/train_yolo_mouse.sh` |
| `read_joints.sh` | TRON2 只读关节 | `bash tool/read_joints.sh` |
| `read_gripper.sh` | TRON2 只读夹爪 | `bash tool/read_gripper.sh` |
| `test_gripper.sh` | 夹爪开合测试 ⚠️会运动 | `bash tool/test_gripper.sh --action open --yes` |
| `mirror_real_to_sim.sh` | 真机 → RViz 镜像 | `bash tool/mirror_real_to_sim.sh --mode joints` |
| `compare_tcp_pose.sh` | FK vs SDK TCP 对比（只读） | `bash tool/compare_tcp_pose.sh --once` |
| `tron_handeye_bringup.sh` | 手眼标定 bringup | `bash tool/tron_handeye_bringup.sh` |
| `tron_handeye_calibrate.sh` | 手眼标定采集 | `bash tool/tron_handeye_calibrate.sh` |
| `tron_handeye_apply_tf.sh` | 加载标定 JSON → TF | `bash tool/tron_handeye_apply_tf.sh` |

### 2.3 `shell/` — 远程服务部署

| 脚本 | 用途 | 启动命令 |
|------|------|----------|
| `start_locateanything_server.sh` | 启动 VLM 服务（前台/后台） | `bash shell/start_locateanything_server.sh [--bg]` |
| `stop_locateanything_server.sh` | 停止后台 VLM 服务 | `bash shell/stop_locateanything_server.sh` |
| `deploy_locateanything_server.sh` | H100 上一键部署 | `bash shell/deploy_locateanything_server.sh` |

### 2.4 `ros_ws/scripts/` — ROS 环境

| 脚本 | 用途 |
|------|------|
| `check_env.sh` | ROS2 / colcon / conda 环境检查 |
| `install_deps.sh` | Eagle ROS 包 apt 依赖 |
| `install_handeye_deps.sh` | 手眼标定 ROS 依赖 |

### 2.5 ROS Launch（非 Embodied 目录，常用 bringup）

| Launch | 用途 | 命令 |
|--------|------|------|
| `eagle_bringup/kinect_live_3d_viz.launch.py` | RViz 3D 可视化栈 | `ros2 launch eagle_bringup kinect_live_3d_viz.launch.py` |
| `tron_sim_pkg/tron_rviz_sim.launch.py` | TRON2 RViz 仿真 | `ros2 launch tron_sim_pkg tron_rviz_sim.launch.py` |
| `tron_handeye_pkg/tron_handeye_bringup.launch.py` | 手眼标定节点组 | 由 `tron_handeye_bringup.sh` 调用 |

---

## 3. 按场景快速启动

### 场景 A — 验证模型（无相机）

```bash
conda activate locateanything
cd ~/eagle/Embodied

# 改 tool/detect_by_text.py 顶部 IMAGE / TEXT，或直接运行
python tool/detect_by_text.py
```

### 场景 B — 离线成片（推荐，效果最接近官方 Demo）

```bash
conda activate locateanything
cd ~/eagle/Embodied

# 1. 录制（改 tool/record_kinect.py 顶部 KINECT_SERIAL / RECORD_SECONDS）
python tool/record_kinect.py

# 2. 离线检测
python tool/detect_video.py \
  --video examples/kinect_YYYYMMDD_HHMMSS.mp4 \
  --text "mouse" \
  --mode phrase \
  --infer-every 3
```

### 场景 C — 实时 VLM 2D 预览

```bash
conda activate locateanything
cd ~/eagle/Embodied

# 改 run/detect_kinect_live.py 顶部 TEXT / KINECT_SERIAL / TRACKER 等
python run/detect_kinect_live.py
```

交互：**q** 退出，**i** 强制 VLM 重推理。

### 场景 D — 实时 VLM 3D（本机，无 RViz）

```bash
conda activate locateanything
cd ~/eagle/Embodied
python run/detect_kinect_live_3d.py
```

### 场景 E — 实时 YOLO 2D

```bash
conda activate locateanything
cd ~/eagle/Embodied
pip install -r requirements-yolo-track.txt   # 首次

# 改 run/detect_kinect_live_yolo.py 顶部 YOLO_MODEL / TARGET_CLASSES
python run/detect_kinect_live_yolo_3d.py
```

### 场景 F — 远程 VLM（本机 Kinect + H100 推理）

**H100 终端：**

```bash
cd ~/eagle/Embodied
bash shell/start_locateanything_server.sh --bg
# 健康检查: curl http://127.0.0.1:8765/health
```

**本机终端（SSH 隧道后）：**

```bash
conda activate locateanything
cd ~/eagle/Embodied

# 改 run/detect_kinect_live.py：
#   VLM_BACKEND = "remote"
#   VLM_SERVER_URL = "http://127.0.0.1:8765"
#   VLM_API_KEY = "<与 LA_API_KEY 一致>"
python run/detect_kinect_live.py
```

详见 [SERVER_DEPLOY.md](SERVER_DEPLOY.md)。

### 场景 G — YOLO 训练 → 部署

```bash
conda activate locateanything
cd ~/eagle/Embodied

# 1. 抽帧
python tool/export_video_frames.py \
  --video examples/kinect_xxx.mp4 \
  --every 5 --out datasets/mouse/raw_images

# 2. 标注后编辑 datasets/mouse/data.yaml

# 3. 训练
bash tool/train_yolo_mouse.sh
# 或: MODEL=yolov8s.pt EPOCHS=100 bash tool/train_yolo_mouse.sh

# 4. 部署：复制 best.pt → models/yolo/，修改 run/detect_kinect_live_yolo*.py 中 YOLO_MODEL
```

完整流程见 [YOLO_TRAIN.md](YOLO_TRAIN.md)。

### 场景 H — TRON2 真机只读

```bash
conda activate locateanything
cd ~/eagle/Embodied
pip install -r requirements-tron2.txt

# 连接机器人 WiFi，ping 10.192.1.2
bash tool/read_joints.sh
bash tool/read_gripper.sh
```

### 场景 I — TRON2 RViz 仿真 + 真机镜像

```bash
# 终端 1 — RViz 仿真
source ~/eagle/ros_ws/setup_eagle_ros.sh
ros2 launch tron_sim_pkg tron_rviz_sim.launch.py

# 终端 2 — 真机镜像（只读）
cd ~/eagle/Embodied
bash tool/mirror_real_to_sim.sh --mode joints

# 终端 3 — 真机镜像（TCP）
bash tool/mirror_real_to_sim.sh --mode tcp --duration 2

```

详见 [TRON_SIM.md](TRON_SIM.md)。

### 场景 J — 手眼标定

```bash
# 终端 1
cd ~/eagle/Embodied
SENSOR_SN=000030413612 bash tool/tron_handeye_bringup.sh

# 终端 2（手动拖臂，Enter 采样，q 保存）
bash tool/tron_handeye_calibrate.sh

# 完成后（或 RViz 验证见 TRON_HANDEYE_BRINGUP.md §4.9）
bash tool/tron_handeye_apply_tf.sh
```

详见 [TRON_HANDEYE_BRINGUP.md](TRON_HANDEYE_BRINGUP.md) **标定操作手册**。

---

## 4. 分脚本启动说明

### 4.1 感知与离线工具

#### `tool/detect_by_text.py`

单图检测，改文件顶部配置后运行：

```bash
python tool/detect_by_text.py
```

| 配置项 | 说明 |
|--------|------|
| `IMAGE` | 输入图片路径 |
| `TEXT` | 检测目标（支持中文） |
| `MODE` | `phrase` / `category` |
| `MODEL_PATH` | LocateAnything-3B 目录 |
| `OUTPUT` / `JSON_PATH` | 可视化与 JSON 输出 |

#### `tool/detect_video.py`

```bash
python tool/detect_video.py \
  --video examples/shubiao.mp4 \
  --text mouse \
  --mode phrase \
  --infer-every 3 \
  --output examples/shubiao_out.mp4 \
  --verbose-model
```

| 参数 | 默认 | 说明 |
|------|------|------|
| `--video` | — | 输入 MP4 |
| `--text` | `mouse` | 检测描述 |
| `--infer-every` | `3` | 每 N 帧 VLM 推理一次 |
| `--max-frames` | `0` | 0=全部 |
| `--output` | 自动命名 | 输出带框视频 |

#### `tool/record_kinect.py`

改文件顶部配置：

```bash
python tool/record_kinect.py
```

| 配置项 | 说明 |
|--------|------|
| `KINECT_SERIAL` | 相机序列号 |
| `CAMERA_FPS` | 5 / 15 / 30 |
| `RECORD_SECONDS` | 录制秒数；0=按 q 停止 |
| `OUTPUT_DIR` | 默认 `examples/` |

#### `tool/export_video_frames.py`

```bash
python tool/export_video_frames.py \
  --video examples/kinect_xxx.mp4 \
  --every 5 \
  --out datasets/mouse/raw_images
```

#### `tool/download_yolo_weights.py`

```bash
python tool/download_yolo_weights.py
# 权重保存到 /home/bbncf305/models/yolo/
```

---

### 4.2 实时 Kinect — LocateAnything（VLM）

#### `run/detect_kinect_live.py`（2D）

```bash
python run/detect_kinect_live.py
```

关键配置（文件顶部）：

| 配置项 | 默认 | 说明 |
|--------|------|------|
| `TEXT` | `mouse` | 检测目标 |
| `KINECT_SERIAL` | `000030413612` | Kinect 序列号 |
| `VLM_BACKEND` | `local` | `local` / `remote` |
| `TRACKER` | `ostrack` | `none` / `csrt` / `ostrack` |
| `INFER_ONCE` | `True` | 启动推理一次后靠追踪 |
| `USE_KALMAN` | `True` | 2D 卡尔曼前馈（仅显示） |
| `NO_DISPLAY` | `False` | True=无窗口后台 |
| `RECORD_PATH` | `None` | 可选录制 MP4 |

#### `run/detect_kinect_live_3d.py`（3D + 可选 ROS）

```bash
# 本机 3D（终端打印 XYZ）
python run/detect_kinect_live_3d.py

# ROS 发布（需 source ROS）
conda activate locateanything
cd ~/eagle/Embodied
source ~/eagle/ros_ws/setup_eagle_ros.sh
python run/detect_kinect_live_3d.py --ros
```

额外配置：`DEPTH_MIN/MAX`、`DEPTH_ROI_SHRINK`、`XYZ_SMOOTH_ALPHA` 等（文件顶部）。

---

### 4.3 实时 Kinect — YOLO

首次安装：

```bash
pip install -r requirements-yolo-track.txt
python tool/download_yolo_weights.py
```

#### `run/detect_kinect_live_yolo.py`（2D）

```bash
python run/detect_kinect_live_yolo.py
```

| 配置项 | 说明 |
|--------|------|
| `YOLO_MODEL` | 权重路径，如 `/home/bbncf305/models/yolo/yolov8s.pt` |
| `TARGET_CLASSES` | 类别过滤，如 `mouse`；空=全部 COCO |
| `TRACKER` | `bytetrack` / `deepsort` |
| `USE_KALMAN` | 2D 前馈 |

#### `run/detect_kinect_live_yolo_3d.py`（3D + 可选 ROS）

```bash
python run/detect_kinect_live_yolo_3d.py
python run/detect_kinect_live_yolo_3d.py --ros
```

---

### 4.4 LocateAnything HTTP 服务

#### 直接启动

```bash
conda activate locateanything
cd ~/eagle/Embodied

export LA_MODEL_PATH=/home/bbncf305/models/LocateAnything-3B
export LA_PORT=8765
export LA_API_KEY=your_key   # 可选鉴权
python tool/locateanything_server.py
```

#### Shell 封装（推荐）

```bash
cd ~/eagle/Embodied

# 前台
bash shell/start_locateanything_server.sh

# 后台
bash shell/start_locateanything_server.sh --bg
bash shell/stop_locateanything_server.sh

# H100 首次部署
bash shell/deploy_locateanything_server.sh
```

环境变量（可在 `start_locateanything_server.sh` 顶部改）：

| 变量 | 默认 | 说明 |
|------|------|------|
| `CUDA_VISIBLE_DEVICES` | `4` | GPU 编号 |
| `LA_MODEL_PATH` | 模型目录 | LocateAnything-3B |
| `LA_PORT` | `8765` | HTTP 端口 |
| `LA_API_KEY` | 见脚本 | 与客户端 `VLM_API_KEY` 一致 |

---

### 4.5 YOLO 训练

```bash
cd ~/eagle/Embodied
bash tool/train_yolo_mouse.sh
```

环境变量覆盖：

```bash
MODEL=yolov8s.pt IMGSZ=1280 EPOCHS=100 BATCH=8 bash tool/train_yolo_mouse.sh
```

输出：`runs/mouse/yolov8s_mouse/weights/best.pt`

---

### 4.6 ROS2 + RViz 3D 可视化（base_Link + 手眼标定）

`kinect_live_3d_viz.launch.py` 已集成手眼标定 TF（**不再使用假 `world` 坐标系**）。  
Fixed Frame = **`base_Link`**；需先完成手眼标定（§4.8），JSON 默认自动取 `calibration/handeye/` 下最新文件。

**终端 1 — RViz + 手眼 TF + 相机视锥：**

```bash
source ~/eagle/ros_ws/setup_eagle_ros.sh
ros2 launch eagle_bringup kinect_live_3d_viz.launch.py
```

或指定标定 JSON：

```bash
ros2 launch eagle_bringup kinect_live_3d_viz.launch.py \
  calibration_json:=/home/bbncf305/eagle/Embodied/calibration/handeye/2026-07-10/2026-07-10_11-16-14_calibration.json
```

launch 自动启动：`tron_handeye_static_tf`（`base_Link` → `rgb_camera_link` → `camera_color_optical_frame`）、物体 Marker、**相机梯形视锥**（`/eagle/camera_fov_markers`）、RViz。

> **勿与** `tron_handeye_apply_tf.sh` **同时运行**（会重复发布 TF）。仅要 TF、不要 RViz 时再用 apply_tf。

**终端 2 — YOLO 3D 感知：**

```bash
conda activate locateanything
source ~/eagle/ros_ws/setup_eagle_ros.sh
cd ~/eagle/Embodied
python run/detect_kinect_live_yolo_3d.py --ros
```

（VLM 管线将 `detect_kinect_live_yolo_3d.py` 换为 `detect_kinect_live_3d.py --ros`。）

**终端 3（可选）— 真机 URDF 进 RViz：**

```bash
cd ~/eagle/Embodied
bash tool/mirror_real_to_sim.sh --mode joints
```

RViz 中可对照 **机器人模型 / 检测球 / 相机视锥** 是否一致。`mirror_real_to_sim.sh` 自动 conda + source ROS。

**自检（另开终端）：**

```bash
source ~/eagle/ros_ws/setup_eagle_ros.sh
ros2 topic hz /eagle/object_pose
ros2 run tf2_ros tf2_echo base_Link camera_color_optical_frame
```

发布 Topic：`/eagle/object_pose`、`/eagle/debug_image`、`/eagle/camera_info`、`/eagle/object_pose_markers`、`/eagle/camera_fov_markers`。

详见 [ROS_DEPLOY.md](ROS_DEPLOY.md)、标定验证 [TRON_HANDEYE_BRINGUP.md](TRON_HANDEYE_BRINGUP.md) §4.9。

---

### 4.7 TRON2 真机工具

环境：`conda activate locateanything`，连接机器人热点。

#### 只读（安全）

```bash
cd ~/eagle/Embodied

# 关节角（WebSocket，推荐）
bash tool/read_joints.sh
ROBOT_IP=10.192.1.2 ACCID=DACH_TRON2A_130 bash tool/read_joints.sh

# 底层 SDK 方式
bash tool/read_joints.sh sdk

# 夹爪状态
bash tool/read_gripper.sh
bash tool/read_gripper.sh sdk
```

对应 Python（一般不必手调）：

```bash
python tool/tron_read_joint_state_ws.py --ip 10.192.1.2 --accid DACH_TRON2A_130
python tool/tron_read_gripper_state_ws.py --ip 10.192.1.2 --accid DACH_TRON2A_130
```

#### 夹爪测试 ⚠️ 会真实运动

```bash
# 先 dry-run
python tool/tron_test_gripper_ws.py --action open --dry-run

bash tool/test_gripper.sh --action open --yes
bash tool/test_gripper.sh --action close --yes
bash tool/test_gripper.sh --action cycle --cycles 2 --hold 2 --yes
```

#### RViz 仿真

```bash
# 终端 1
source ~/eagle/ros_ws/setup_eagle_ros.sh
ros2 launch tron_sim_pkg tron_rviz_sim.launch.py

# 终端 2 — 发送预设末端指令
ros2 run tron_sim_pkg tron_send_arm_cmd --preset home --duration 2
ros2 run tron_sim_pkg tron_send_arm_cmd --preset reach --duration 2

# 终端 3 — 真机镜像
cd ~/eagle/Embodied
bash tool/mirror_real_to_sim.sh --print-only      # 仅打印，无需 RViz
bash tool/mirror_real_to_sim.sh --mode joints     # 精确关节镜像
bash tool/mirror_real_to_sim.sh --mode tcp --duration 2
```

`mirror_real_to_sim.sh` 自动 `conda activate locateanything` + source ROS，**勿用 `ros2 run`**。

---

### 4.8 手眼标定（TRON2 + Kinect + ArUco）

> **逐步操作** → [TRON_HANDEYE_BRINGUP.md](TRON_HANDEYE_BRINGUP.md) **「标定操作手册（快速上手）」**  
> 结果目录说明 → [calibration/handeye/README.md](../calibration/handeye/README.md)

Kinect 经 **azure_kinect_ros_driver**（内参 + URDF）；ArUco 为 **handeye opencv_aruco_pose_node**。

一次性准备：

```bash
bash ~/eagle/ros_ws/scripts/install_handeye_deps.sh
bash ~/eagle/ros_ws/scripts/install_kinect_ros_driver.sh
cd ~/handeye_calibration && colcon build --symlink-install
cd ~/eagle/ros_ws && colcon build --packages-select tron_handeye_pkg tron_sim_pkg tron_description \
  --cmake-args -DPython3_EXECUTABLE=/usr/bin/python3
conda activate locateanything && pip install opencv-python websocket-client
```

标定前：量 ArUco 边长 → 写入 `config/tron_handeye.yaml` 的 `marker_size`；板固定 **右臂 TCP**。

**终端 1 — Bringup：**

```bash
cd ~/eagle/Embodied
SENSOR_SN=000030413612 bash tool/tron_handeye_bringup.sh
```

**终端 2 — 采集**（手动拖臂，Enter 采样，≥12 组，q 保存）：

```bash
cd ~/eagle/Embodied
bash tool/tron_handeye_calibrate.sh
```

**加载 TF（仅单独要 TF、不跑 RViz 时）：**

```bash
bash tool/tron_handeye_apply_tf.sh
PUBLISH_EAGLE_BRIDGE=true bash tool/tron_handeye_apply_tf.sh   # 对接 Eagle 感知
```

若已用 `kinect_live_3d_viz.launch.py`，**无需再跑** apply_tf（launch 内已含 TF）。

**标定结果在 RViz 中验证（推荐，三终端）** → [TRON_HANDEYE_BRINGUP.md](TRON_HANDEYE_BRINGUP.md) §4.9

结果：`Embodied/calibration/handeye/YYYY-MM-DD/*_calibration.json`

**pyk4a → Azure ROS 驱动迁移复盘**（识别问题根因）→ [calibration/handeye/logs/2026-07-10_pyk4a_vs_azure_ros_driver.log](../calibration/handeye/logs/2026-07-10_pyk4a_vs_azure_ros_driver.log)

完整参数、launch 透传、故障排查 → [TRON_HANDEYE_BRINGUP.md](TRON_HANDEYE_BRINGUP.md)

---

## 5. 配置方式对照

| 类型 | 脚本 | 改参数方式 |
|------|------|------------|
| 文件顶部配置 | `run/detect_kinect_live*.py`、`tool/record_kinect.py`、`tool/detect_by_text.py` | 编辑「用户配置」区，保存后 `python ...` |
| 命令行参数 | `tool/detect_video.py`、`tool/export_video_frames.py` | `python tool/xxx.py --help` |
| CLI 开关 | `run/*_3d.py` | 仅 `--ros`、`--ros-frame` |
| Shell 环境变量 | `read_joints.sh`、`tron_handeye_*.sh`、`start_locateanything_server.sh` | `ROBOT_IP=... bash tool/xxx.sh` |
| YAML 配置文件 | `config/tron_handeye.yaml` | 编辑后重启 bringup/calibrate |

---

## 6. 管线选型

```
                    ┌─ record_kinect.py ──► detect_video.py（离线，精度高）
                    │
Kinect (pyk4a) ─────┼─ detect_kinect_live.py（VLM+OSTrack 2D）
                    ├─ detect_kinect_live_3d.py [--ros]（VLM+深度+RViz）
                    ├─ detect_kinect_live_yolo.py（YOLO 2D，低延迟）
                    └─ detect_kinect_live_yolo_3d.py [--ros]（YOLO 3D+RViz）

VLM 算力不足 ──► shell/start_locateanything_server.sh + VLM_BACKEND=remote

TRON2 真机 ────► read_joints / read_gripper / mirror_real_to_sim
标定 base↔cam ► tron_handeye_bringup + calibrate → kinect_live_3d_viz + yolo_3d --ros
```

| 需求 | 推荐脚本 |
|------|----------|
| 快速验模型 | `tool/detect_by_text.py` |
| 离线成片 | `record_kinect.py` → `detect_video.py` |
| 实时跟手（开放词汇） | `run/detect_kinect_live.py` + OSTrack |
| 实时 3D + RViz（手眼 base_Link） | `kinect_live_3d_viz.launch.py` + `detect_kinect_live_yolo_3d.py --ros`（+ 可选 `mirror_real_to_sim.sh`） |
| 低延迟固定类别 | `run/detect_kinect_live_yolo_3d.py` |
| 远程 GPU 推理 | `shell/start_locateanything_server.sh` + `VLM_BACKEND=remote` |
| 自训练 mouse | [YOLO_TRAIN.md](YOLO_TRAIN.md) + `train_yolo_mouse.sh` |
| TRON2 手眼标定 | [TRON_HANDEYE_BRINGUP.md](TRON_HANDEYE_BRINGUP.md) |

---

## 7. 常见问题

| 现象 | 处理 |
|------|------|
| Kinect 打不开 | 检查 USB3、供电、序列号；`ldconfig -p \| grep libk4a` |
| conda 与 ROS 冲突 | 编译 ros_ws 用 `/usr/bin/python3`；运行 `--ros` 脚本前 source ROS |
| `--ros` ImportError | `source ~/eagle/ros_ws/setup_eagle_ros.sh` |
| VLM 很慢 | 降 `INFER_SCALE`；或 `VLM_BACKEND=remote` |
| YOLO 检不到 mouse | COCO 类精度有限 → 自训练，见 YOLO_TRAIN.md |
| TRON2 无数据 | 连热点、`ping 10.192.1.2`、`pip install websocket-client` |
| 手眼 ArUco 无输出 / 崩溃 | 确认 `install_kinect_ros_driver.sh` 已编译；`locateanything` 内 `opencv-python>=4.7` |
| `缺少 tf_transformations` | `pip install transforms3d`；或 `sudo apt install python3-transforms3d` |

---

## 8. 相关文档

| 文档 | 内容 |
|------|------|
| [SCRIPTS.md](SCRIPTS.md) | 各脚本参数详解、性能参考、卡尔曼调参 |
| [ROS_DEPLOY.md](ROS_DEPLOY.md) | ROS Topic、RViz 配置、相机高度 |
| [YOLO_TRAIN.md](YOLO_TRAIN.md) | 数据集采集与训练 |
| [SERVER_DEPLOY.md](SERVER_DEPLOY.md) | H100 远程 VLM、SSH 隧道 |
| [TRON2.md](TRON2.md) | TRON2 网络、SDK、URDF |
| [TRON_SIM.md](TRON_SIM.md) | RViz 仿真、真机镜像 |
| [TRON_HANDEYE.md](TRON_HANDEYE.md) | 手眼标定原理 |
| [TRON_HANDEYE_BRINGUP.md](TRON_HANDEYE_BRINGUP.md) | 手眼标定脚本详细参数 |
