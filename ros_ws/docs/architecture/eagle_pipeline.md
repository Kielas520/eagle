# Eagle 感知管道架构

> 日期：2026-07-13
> 状态：已实现
> 相关包：`eagle_interfaces`, `eagle_viz_pkg`, `eagle_bringup`

---

## 一、概述

Eagle 感知管道将 LocateAnything（`~/eagle/Embodied`）的 3D 物体检测结果接入 ROS2 生态，并在 RViz 中进行可视化。

## 二、管道流程

```
┌──────────────────────────────────────┐
│  LocateAnything (conda 环境)          │
│  run/detect_kinect_live_3d.py --ros  │
│                                      │
│  发布 ObjectPoseArray                 │
│  topic: /eagle/object_pose           │
│  坐标系: camera_color_optical_frame  │
└──────────────┬───────────────────────┘
               │
               ▼
┌──────────────────────────────────────┐
│  eagle_viz_pkg                       │
│                                      │
│  object_pose_marker_node             │
│  ├─ 订阅 /eagle/object_pose          │
│  ├─ TF 变换: optical → base_Link     │
│  ├─ 球体标注（按物体名着色）         │
│  ├─ 文字标签                         │
│  ├─ 相机→物体射线                    │
│  └─ 发布 /eagle/object_pose_markers  │
│                                      │
│  camera_fov_marker_node              │
│  ├─ 订阅 /eagle/camera_info          │
│  ├─ 计算视锥体（近面/远面）          │
│  └─ 发布 /eagle/camera_fov_markers   │
└──────────────┬───────────────────────┘
               │
               ▼
┌──────────────────────────────────────┐
│  tron_handeye_pkg                    │
│  handeye_static_tf_node              │
│  ├─ 读取 *_calibration.json          │
│  └─ 发布 base_Link → rgb_camera_link │
│     静态 TF                           │
└──────────────┬───────────────────────┘
               │
               ▼
┌──────────────────────────────────────┐
│  RViz2 (eagle_3d.rviz)               │
│  Fixed Frame: base_Link              │
│  显示:                               │
│  ├─ ObjectPoseMarkers (球体+标签)    │
│  ├─ CameraFov (视锥体)               │
│  ├─ TF (base_Link, rgb_camera_link) │
│  ├─ Grid (base_Link 参考)            │
│  └─ DebugImage                       │
└──────────────────────────────────────┘
```

---

## 三、坐标系约定

### 3.1 新旧两种模式

| 模式 | `coordinate_mode` | Fixed Frame | 说明 |
|------|-------------------|-------------|------|
| **现代** (推荐) | `base_link` | `base_Link` | 依赖手眼标定 TF，Marker 先发布在 `camera_color_optical_frame`，由 TF 变换到 `base_Link` |
| **旧版** | `world` | `world` | 假地面平面，`optical_to_world()` 硬编码投影 |

### 3.2 TF 链

```
base_Link ──[handeye JSON]──▶ rgb_camera_link ──[REP-103]──▶ camera_color_optical_frame
                                               (仅 publish_eagle_bridge=true)
```

默认 `publish_eagle_bridge=false`，即 handeye JSON 的 camera 帧直接等于光学/针孔语义，不需要 REP-103 桥梁。

---

## 四、关键节点详解

### 4.1 `object_pose_marker_node`

| 参数 | 默认值 | 说明 |
|------|--------|------|
| `topic` | `/eagle/object_pose` | 订阅的 ObjectPoseArray 话题 |
| `marker_topic` | `/eagle/object_pose_markers` | 发布的可视化话题 |
| `coordinate_mode` | `base_link` | 坐标系模式 |
| `fixed_frame` | `base_Link` | RViz Fixed Frame |
| `marker_scale` | `0.03` | 球体半径 (m) |
| `marker_lifetime_sec` | `0.8` | Marker 存活时间 |
| `show_ground` | `true` | 显示半透明地面 |
| `show_ray` | `true` | 显示相机→物体射线 |
| `show_conveyor` | `false` | 传送带追踪 |
| `conveyor_target` | `mouse` | 传送带追踪物体名 |

**可视化元素（按每个物体生成）：**
- 球体 Marker：颜色由物体名哈希决定
- 文字标签：显示物体名
- 射线：从 `camera_color_optical_frame` 原点指向物体
- 可选传送带：平滑追踪指定物体的 Z 坐标

### 4.2 `camera_fov_marker_node`

| 参数 | 默认值 | 说明 |
|------|--------|------|
| `near_m` | `0.35` | 近裁面距离 |
| `far_m` | `2.0` | 远裁面距离 |
| `width` | `1280` | 默认图像宽度（无 camera_info 时） |
| `height` | `720` | 默认图像高度 |
| `fx` / `fy` | `922.0` | 默认焦距 |
| `camera_frame` | `rgb_camera_link` | 视锥体参考系 |
| `publish_rate_hz` | `2.0` | 发布频率 |

**从 CameraInfo 重建视锥体：**
使用 `_image_corners_at_depth()` 根据相机内参计算四个角点，连接成线框，可选半透明面。

### 4.3 `handeye_static_tf_node`

| 参数 | 默认值 | 说明 |
|------|--------|------|
| `parent_frame` | `base_Link` | TF 父帧 |
| `camera_frame` | `rgb_camera_link` | TF 子帧（相机帧） |
| `calibration_json` | (空) | 手眼标定 JSON 路径 |
| `publish_eagle_bridge` | `false` | 是否额外发布 REP-103 桥接 TF |

---

## 五、启动参数

`kinect_live_3d_viz.launch.py` 支持的 launch 参数：

| 参数 | 默认值 | 说明 |
|------|--------|------|
| `use_rviz` | `true` | 是否启动 RViz2 |
| `calibration_json` | (自动发现) | 手眼标定 JSON；空则取 `~/eagle/Embodied/calibration/handeye/` 下最新文件 |

---

## 六、配置文件

| 文件 | 用途 |
|------|------|
| `eagle_viz_pkg/config/object_pose_marker.yaml` | `world` 模式参数（旧版） |
| `eagle_viz_pkg/config/object_pose_marker_base_link.yaml` | `base_link` 模式参数（推荐） |
| `eagle_viz_pkg/config/camera_fov_marker.yaml` | 相机视锥体参数 |
| `eagle_bringup/rviz/eagle_3d.rviz` | RViz 布局：Fixed Frame=base_Link, 相机距 1.8m, pitch 0.8, yaw 0.6 |
| `tron_handeye_pkg/config/tron_handeye.yaml` | 统一标定参数（含 handeye_static_tf 段） |

---

## 七、外部集成

感知节点本身运行在 **conda `locateanything` 环境**中，不在 ros_ws 内：

```
$ conda activate locateanything
$ source ~/eagle/ros_ws/setup_eagle_ros.sh
$ cd ~/eagle/Embodied
$ python run/detect_kinect_live_3d.py --ros
```

conda 环境需要能够 `import eagle_interfaces.msg`（由 `setup_eagle_ros.sh` 的 `source install/setup.bash` 提供）。
