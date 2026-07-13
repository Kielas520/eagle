# 手眼标定架构

> 日期：2026-07-13
> 状态：已实现
> 相关包：`tron_handeye_pkg`

---

## 一、概述

TRON2 手眼标定子系统实现 **eye-to-hand**（相机固定、标定板在机器人上）模式。通过采集 ArUco 标记位姿 + 机器人末端位姿对，计算相机与机器人基座之间的变换矩阵。

---

## 二、标定管道

```
┌──────────────────┐     ┌──────────────────┐
│  Azure Kinect    │     │  TRON2 Robot      │
│  (固定安装)      │     │  ArUco 固定在末端  │
└────────┬─────────┘     └────────┬─────────┘
         │                        │
         ▼                        ▼
┌──────────────────┐     ┌──────────────────────┐
│ ArUco 检测       │     │ TCP 位姿发布          │
│ tron_aruco_pose  │     │ tron_tcp_pose_publisher│
│                  │     │                      │
│ /aruco_single    │     │ /end_pose            │
│   /pose          │     │ (base_Link)          │
│ (rgb_camera_link)│     │                      │
└────────┬─────────┘     └────────┬─────────────┘
         │                        │
         └────────┬───────────────┘
                  ▼
┌──────────────────────────────────┐
│ HandEyeCalibrationNode           │
│ (扩展 handeye_calibration)      │
│                                  │
│  交互式采样:                     │
│    Enter → 采集 pose 对          │
│    d → 撤销上一对                │
│    q → 计算并保存 JSON           │
│                                  │
│  算法: eye-to-hand               │
│  最少样本数: min_num=12          │
│                                  │
│  输出: *_calibration.json        │
│    { position: [x,y,z],          │
│      orientation: [x,y,z,w] }    │
└──────────────────┬───────────────┘
                   ▼
┌──────────────────────────────────┐
│ handeye_static_tf_node           │
│  读取 calibration JSON           │
│  发布 base_Link → rgb_camera_link│
│  静态 TF                         │
└──────────────────────────────────┘
```

---

## 三、关键节点

### 3.1 `tron_aruco_pose_node`

| 参数 | 默认值 | 说明 |
|------|--------|------|
| `marker_size` | `0.10` m | ArUco 标记边长 |
| `dictionary` | `DICT_4X4_1000` | ArUco 字典类型 |
| `camera_frame` | `rgb_camera_link` | 输出 pose 的 frame_id |

**行为：**
- 订阅 `/rgb/image_raw` 和 `/rgb/camera_info`
- 检测最大 ArUco 标记 → `cv2.solvePnP(SOLVEPNP_ITERATIVE)` → 发布 `/aruco_single/pose`
- 同步发布 `/aruco_single/result`（标注后的图像）

需要 **OpenCV >= 4.7**（来自 conda `locateanything` 环境）。

### 3.2 `tron_tcp_pose_publisher`

| 参数 | 默认值 | 说明 |
|------|--------|------|
| `source` | `sdk_pose` | 数据源：`ws` / `sdk_pose` / `joint_states` |
| `arm` | `right` | 获取哪条臂的位姿 |
| `publish_rate` | (配置) | 发布频率 |

发布 `/end_pose`（PoseStamped, frame_id=base_Link）。

**三种数据源：**

| 源 | 方法 | 精度 | 适用场景 |
|----|------|------|----------|
| `sdk_pose` | SDK `request_get_move_pose` | 最高（SDK 内部 FK） | 默认推荐 |
| `ws` | WebSocket 关节 + URDF FK | 次高 | 无 SDK 可用时 |
| `joint_states` | 订阅 `/joint_states` + URDF FK | 次高 | 仿真环境 |

### 3.3 `tron_handeye_calibration_node`

扩展自 `handeye_calibration` 包的 `HandEyeCalibrationNode`：
- 覆盖 `subscribe_message()` 等待 marker 和 robot PoseStamped
- 覆盖 `get_poses()` 实现交互式采样
- 打印采样对的详细信息（robot_inv 平移、marker 平移、原始 xyz/rpy）

### 3.4 `handeye_static_tf_node`

从标定 JSON 发布静态 TF。详见 [Eagle 感知管道](eagle_pipeline.md) 第 4.3 节。

---

## 四、配置文件

`tron_handeye_pkg/config/tron_handeye.yaml` 是统一标定配置文件（114行），包含以下段：

| 段 | 关键参数 |
|----|----------|
| `tron_handeye_bringup` | bringup 开关 |
| `azure_kinect` | `fps=5`, `res=1536P` |
| `opencv_aruco_pose_node` | `marker_size=0.10`, `dictionary=DICT_4X4_1000` |
| `tron_tcp_pose_publisher` | `source=sdk_pose`, `arm=right` |
| `tron_handeye_static_tf` | `parent=base_Link`, `camera_frame=rgb_camera_link`, `publish_eagle_bridge=false` |
| `handeye_calibration` | `mode=eye_to_hand`, `min_num=12` |

---

## 五、启动

### 完整 bringup

```bash
bash ~/eagle/Embodied/tool/tron_handeye_bringup.sh
```

启动内容：Azure Kinect 驱动 + ArUco 检测 + TCP 位姿发布 + 可选静态 TF。

### 标定采样

启动 bringup 后，手动运行标定节点：

```bash
ros2 run tron_handeye_pkg tron_handeye_calibration_node
```

交互式操作：
- **Enter** — 采样一对
- **d** — 撤销上次采样
- **q** — 计算标定并保存 JSON

### 标定完成后

标定 JSON 输出路径需告知 `handeye_static_tf_node`，启动感知管道时自动发现：

```
~/eagle/Embodied/calibration/handeye/**/*_calibration.json
```

---

## 六、外部依赖

| 依赖 | 安装方式 |
|------|----------|
| `handeye_calibration` | 手动编译到 `~/handeye_calibration` |
| `azure_kinect_ros_driver` | `bash scripts/install_kinect_ros_driver.sh` |
| `libk4a1.4-dev` | Azure Kinect SDK (apt/snap) |
| `python3-transforms3d` | apt |
| `ros-humble-tf-transformations` | apt |
| `websocket-client` | pip（系统 Python） |
| OpenCV >= 4.7 | conda `locateanything` |
| `pyk4a` | conda `locateanything`（kinect_pyk4a_publisher 备选） |

---

## 七、备选：pyk4a 直连

`kinect_pyk4a_publisher.py` 提供不依赖 ROS Kinect 驱动的备选方案：
- 使用 `pyk4a` 库直接打开设备
- 发布 `/rgb/image_raw` (bgr8) + `/rgb/camera_info` (plumb_bob)
- frame_id = `rgb_camera_link`
- 设备选择：环境变量 `SENSOR_SN` 或 `KINECT_DEVICE_ID`
- 需要 conda `locateanything` 环境
