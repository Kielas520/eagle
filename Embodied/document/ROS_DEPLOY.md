# Eagle ROS2 部署与 RViz 可视化指南

参考 [Magpie](https://github.com/NVlabs/Eagle) 项目的 Topic 驱动架构，将 LocateAnything Kinect 3D 检测接入 ROS2，并通过 RViz2 可视化。

---

## 1. 架构概览

与 Magpie 不同，Eagle 当前阶段**不依赖** `azure_kinect_ros_driver`：Kinect 仍由 `pyk4a` 直接取流（`run/detect_kinect_live_*_3d.py`），仅将结果发布为 ROS Topic。

**RViz 坐标系（2026-07 起）**：使用手眼标定 **`base_Link`**，不再使用假 `world` + `camera_height_m`。

```
run/detect_kinect_live_yolo_3d.py --ros   （或 detect_kinect_live_3d.py --ros）
    │ pyk4a 取流 + 检测 + 深度反投影
    ├─► /eagle/object_pose          (eagle_interfaces/ObjectPoseArray, 光学系)
    ├─► /eagle/debug_image          (sensor_msgs/Image)
    └─► /eagle/camera_info          (sensor_msgs/CameraInfo)

kinect_live_3d_viz.launch.py
    ├─► tron_handeye_static_tf      TF: base_Link → rgb_camera_link → camera_color_optical_frame
    ├─► object_pose_marker_node     物体 Marker（经 TF 显示在 base_Link）
    ├─► camera_fov_marker_node      相机梯形视锥 /eagle/camera_fov_markers
    └─► rviz2                       Fixed Frame: base_Link

可选: mirror_real_to_sim.sh --mode joints   真机 URDF → /joint_states → RViz 机器人模型
```

**坐标系**：

| 系 | 说明 |
|----|------|
| `camera_color_optical_frame` | 检测输出：+X 右、+Y 下、+Z 前 |
| `base_Link` | TRON 机器人基座；RViz Fixed Frame；由手眼标定 JSON 与相机光学系桥接 |

---

## 2. 环境要求

| 组件 | 版本 |
|------|------|
| Ubuntu | **22.04** |
| ROS2 | **Humble** |
| conda 环境 | `locateanything`（与 Embodied 推理相同） |
| 编译工具 | `colcon`, `rosdep` |

### 一键环境检查

```bash
bash ~/eagle/ros_ws/scripts/check_env.sh
```

### 环境初始化

```bash
# 每次新终端（或写入 ~/.bashrc 已自动 source）
source ~/eagle/ros_ws/setup_eagle_ros.sh
```

---

## 3. 编译 ROS 工作空间

```bash
# 安装系统依赖（首次）
bash ~/eagle/ros_ws/scripts/install_deps.sh

# 编译
cd ~/eagle/ros_ws
source /opt/ros/humble/setup.bash
colcon build --symlink-install
source setup_eagle_ros.sh
```

---

## 4. 启动与验证

**前提**：已完成 TRON2 手眼标定，`Embodied/calibration/handeye/.../*_calibration.json` 存在。  
详见 [TRON_HANDEYE_BRINGUP.md](TRON_HANDEYE_BRINGUP.md) §4.9、[BRINGUP.md](BRINGUP.md) §4.6。

### 终端 1：RViz + 手眼 TF + 相机视锥

```bash
source ~/eagle/ros_ws/setup_eagle_ros.sh
ros2 launch eagle_bringup kinect_live_3d_viz.launch.py
```

指定标定 JSON（可选）：

```bash
ros2 launch eagle_bringup kinect_live_3d_viz.launch.py \
  calibration_json:=/path/to/xxx_calibration.json
```

将自动启动：
- `tron_handeye_static_tf` — `base_Link` → `rgb_camera_link` → `camera_color_optical_frame`
- `eagle_object_pose_marker_node` — 物体 3D Marker
- `eagle_camera_fov_marker_node` — 梯形视锥 `/eagle/camera_fov_markers`
- `rviz2` — `eagle_3d.rviz`（Fixed Frame = `base_Link`）

> 勿与 `tron_handeye_apply_tf.sh` 同时运行。

### 终端 2：YOLO 3D 感知

```bash
conda activate locateanything
source ~/eagle/ros_ws/setup_eagle_ros.sh
cd ~/eagle/Embodied
python run/detect_kinect_live_yolo_3d.py --ros
```

（VLM 管线：`python run/detect_kinect_live_3d.py --ros`）

### 终端 3（可选）：真机 URDF 进 RViz

```bash
cd ~/eagle/Embodied
bash tool/mirror_real_to_sim.sh --mode joints
```

### 自检（另开终端）

```bash
source ~/eagle/ros_ws/setup_eagle_ros.sh
ros2 topic list | grep eagle
ros2 topic hz /eagle/object_pose
ros2 run tf2_ros tf2_echo base_Link camera_color_optical_frame
```

---

## 5. RViz 可视化配置

launch 已预加载 `eagle_3d.rviz`，默认包含以下 Display：

| Display | Topic / 设置 | 作用 |
|---------|-------------|------|
| **Fixed Frame** | `base_Link` | 机器人基座（手眼标定） |
| **Grid** | Reference Frame = `base_Link` | 地面参考网格 |
| **TF** | `base_Link`、`rgb_camera_link`、`camera_color_optical_frame` | 手眼 TF 链 |
| **CameraFov** | `/eagle/camera_fov_markers` | 相机梯形视锥 |
| **ObjectPoseMarkers** | `/eagle/object_pose_markers` | 检测物体 + 射线 |
| **DebugImage** | `/eagle/debug_image` | 带检测框的 2D 图像 |

### 坐标系说明

检测脚本发布的光学系 XYZ（`camera_color_optical_frame`）。Marker 经 TF 变换后在 RViz 中以 **`base_Link`** 显示；物体标签同时显示 `base:` 与 `cam:` 坐标。

### 调整视锥远近

编辑 `ros_ws/src/eagle_viz_pkg/config/camera_fov_marker.yaml` 中 `near_m` / `far_m`，重启 launch 即可。

### 旧版 world 模式（legacy）

若需假 `world` 地面坐标，使用 `object_pose_marker.yaml`（`coordinate_mode: world`）并自行启动 `world_frame_node`；**手眼验证请用默认 base_Link 流程**。

### 手动添加 Display（若配置丢失）

1. 打开 RViz2，**Fixed Frame** 设为 `base_Link`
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
| RViz 无 Marker | 感知节点未运行 | 确认 `run/detect_kinect_live_3d.py --ros` 在跑 |
| RViz Fixed Frame 报红 | TF 未发布 | 确认 `kinect_live_3d_viz.launch.py` 已启动且标定 JSON 存在；`tf2_echo base_Link camera_color_optical_frame` |
| 球体位置不对 | 深度无效 | 检查 Kinect 深度对齐；调 `DEPTH_ROI_SHRINK` |
| 节点互相看不到 | DOMAIN ID 不一致 | 各终端 `echo $ROS_DOMAIN_ID` 保持一致 |
| Marker 闪烁 | lifetime 太短 | 调大 `eagle_viz_pkg/config/object_pose_marker.yaml` 中 `marker_lifetime_sec` |

---

## 9. 相关文档

- [SCRIPTS.md](SCRIPTS.md) — `run/detect_kinect_live_3d.py` 参数说明
- [ARCHITECTURE.md](ARCHITECTURE.md) — 系统架构与数据流
- [SERVER_DEPLOY.md](SERVER_DEPLOY.md) — 远程 VLM 服务部署
- [Magpie bringup 指南](/home/bbncf305/Magpie/docs/startup/bringup.md) — 完整机械臂管线参考
