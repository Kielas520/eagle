# Eagle ROS2 部署与 RViz 可视化指南

参考 [Magpie](https://github.com/NVlabs/Eagle) 项目的 Topic 驱动架构，将 LocateAnything Kinect 3D 检测接入 ROS2，并通过 RViz2 可视化。

---

## 1. 架构概览

与 Magpie 不同，Eagle 当前阶段**不依赖** `azure_kinect_ros_driver`：Kinect 仍由 `pyk4a` 直接取流（`detect_kinect_live_3d.py`），仅将结果发布为 ROS Topic。

```
detect_kinect_live_3d.py --ros
    │ pyk4a 取流 + VLM + OSTrack + 深度反投影
    ├─► /eagle/object_pose          (eagle_interfaces/ObjectPoseArray)
    ├─► /eagle/debug_image          (sensor_msgs/Image，带框标注)
    ├─► /eagle/camera_info          (sensor_msgs/CameraInfo)
    └─► TF: camera_color_optical_frame → <目标名>_0

eagle_viz_pkg（由 launch 启动）
    ├─► camera_static_tf_node       TF: camera_link → camera_color_optical_frame
    └─► object_pose_marker_node     /eagle/object_pose → /eagle/object_pose_markers

RViz2
    ├─ MarkerArray: /eagle/object_pose_markers（3D 球体 + 文字）
    ├─ Image:       /eagle/debug_image（2D 检测预览）
    └─ TF:          相机坐标系 + 各目标坐标系
```

**坐标系**：`camera_color_optical_frame`（REP-103 光学坐标系）
- +X：右
- +Y：下
- +Z：前（深度方向）

与 `detect_kinect_live_3d.py` 控制台输出的 `cam XYZ(m)` 一致。

---

## 2. 环境要求

| 组件 | 版本 |
|------|------|
| Ubuntu | 22.04 |
| ROS2 | Humble |
| conda 环境 | `locateanything`（与 Embodied 推理相同） |
| 编译工具 | `colcon`, `rosdep` |

> 本机若仅有 ROS Noetic，需在 Ubuntu 22.04 + ROS2 Humble 机器上编译运行。

---

## 3. 编译 ROS 工作空间

```bash
# 安装 ROS2 依赖（首次）
sudo apt update
sudo apt install -y \
  ros-humble-rviz2 \
  ros-humble-cv-bridge \
  ros-humble-tf2-ros \
  ros-humble-vision-msgs \
  python3-colcon-common-extensions

# 编译
cd ~/eagle/ros_ws
source /opt/ros/humble/setup.bash
colcon build --symlink-install
source install/setup.bash
```

---

## 4. 启动与验证

### 终端 1：RViz 可视化栈

```bash
source /opt/ros/humble/setup.bash
source ~/eagle/ros_ws/install/setup.bash
ros2 launch eagle_bringup kinect_live_3d_viz.launch.py
```

将自动启动：
- `eagle_camera_static_tf` — 相机静态 TF
- `eagle_object_pose_marker_node` — 3D Marker 转换
- `rviz2` — 加载 `eagle_3d.rviz` 配置

### 终端 2：感知节点（验证脚本）

```bash
conda activate locateanything
cd ~/eagle/Embodied

# 先按 SCRIPTS.md 修改脚本顶部配置（TEXT、MODEL_PATH 等）
python detect_kinect_live_3d.py --ros
```

### 终端 3：检查 Topic（可选）

```bash
source /opt/ros/humble/setup.bash
source ~/eagle/ros_ws/install/setup.bash

ros2 topic list | grep eagle
# 应看到:
#   /eagle/camera_info
#   /eagle/debug_image
#   /eagle/object_pose
#   /eagle/object_pose_markers

ros2 topic hz /eagle/object_pose
ros2 topic echo /eagle/object_pose --once
```

---

## 5. RViz 可视化配置

launch 已预加载 `eagle_3d.rviz`，默认包含以下 Display：

| Display | Topic / 设置 | 作用 |
|---------|-------------|------|
| **Fixed Frame** | `camera_color_optical_frame` | 世界坐标系（相机光学系） |
| **Grid** | Reference Frame = `camera_color_optical_frame` | 地面参考网格 |
| **TF** | — | 显示相机系与各目标子坐标系 |
| **ObjectPoseMarkers** | `/eagle/object_pose_markers` | 3D 球体 + 文字标签 |
| **DebugImage** | `/eagle/debug_image` | 带检测框的 2D 图像 |

### 手动添加 Display（若配置丢失）

1. 打开 RViz2，将左上角 **Fixed Frame** 设为 `camera_color_optical_frame`
2. 点击 **Add** → **By topic**：
   - `/eagle/object_pose_markers` → **MarkerArray**
   - `/eagle/debug_image` → **Image**
3. 点击 **Add** → **By display type** → **TF**，勾选 Show Names / Show Axes
4. 调整 **Orbit** 视角：Distance ≈ 2.5，Focal Point Z ≈ 1.0（看向相机前方 1 米处）

### 预期效果

- RViz 3D 视图中出现**彩色球体**，位置对应检测目标在相机前方的 XYZ（米）
- 球体上方有文字标签，如 `mouse_0 (0.12,-0.05,0.85)`
- 右下角 **DebugImage** 面板显示带绿框的实时画面
- **TF** 树中可见 `camera_color_optical_frame` → `mouse_0` 等子坐标系

---

## 6. 与 Magpie 的对应关系

| Magpie | Eagle（本仓库） | 说明 |
|--------|----------------|------|
| `azure_kinect_ros_driver` | `pyk4a`（脚本内） | Eagle 暂不经过 ROS 相机驱动 |
| `/camera/color/image_raw` | — | 图像仅在 `/eagle/debug_image` |
| `/tracking/result` | — | 追踪在脚本内部完成 |
| `/object_pose/target` | `/eagle/object_pose` | 3D 位姿（相机系） |
| `/object_pose_markers` | `/eagle/object_pose_markers` | RViz Marker |
| `base_link` 变换 | 暂未实现 | 需手眼标定 JSON 后可扩展 |
| `magpie_interfaces` | `eagle_interfaces` | 消息定义兼容 ObjectPose 格式 |

后续若需对接机械臂，可参考 Magpie `object_pose_pkg` 增加 `base_link` TF 变换。

---

## 7. ROS 包说明

```
ros_ws/src/
├── eagle_interfaces/     # ObjectPose、ObjectPoseArray 消息
├── eagle_viz_pkg/        # Marker 节点、相机静态 TF
└── eagle_bringup/        # launch + rviz 配置
```

---

## 8. 常见问题

| 现象 | 原因 | 解决 |
|------|------|------|
| `--ros` 报 ImportError | 未 source ROS2 | `source /opt/ros/humble/setup.bash` |
| RViz 无 Marker | 感知节点未运行 | 确认 `detect_kinect_live_3d.py --ros` 在跑 |
| RViz Fixed Frame 报红 | TF 未发布 | 确认 launch 中 `camera_static_tf_node` 已启动 |
| 球体位置不对 | 深度无效 | 检查 Kinect 深度对齐；调 `DEPTH_ROI_SHRINK` |
| 节点互相看不到 | DOMAIN ID 不一致 | 各终端 `echo $ROS_DOMAIN_ID` 保持一致 |
| Marker 闪烁 | lifetime 太短 | 调大 `eagle_viz_pkg/config/object_pose_marker.yaml` 中 `marker_lifetime_sec` |

---

## 9. 相关文档

- [SCRIPTS.md](SCRIPTS.md) — `detect_kinect_live_3d.py` 参数说明
- [ARCHITECTURE.md](ARCHITECTURE.md) — 系统架构与数据流
- [SERVER_DEPLOY.md](SERVER_DEPLOY.md) — 远程 VLM 服务部署
- [Magpie bringup 指南](/home/bbncf305/Magpie/docs/startup/bringup.md) — 完整机械臂管线参考
