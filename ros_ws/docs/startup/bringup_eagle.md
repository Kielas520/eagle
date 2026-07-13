# Eagle 感知启动指南

> 日期：2026-07-13
> 状态：已实现
> 前置：手眼标定已完成（`*_calibration.json` 存在）
> 硬件：Azure Kinect DK 连接

---

## 一、快速启动

### 终端 1: RViz 可视化

```bash
source ~/eagle/ros_ws/setup_eagle_ros.sh
ros2 launch eagle_bringup kinect_live_3d_viz.launch.py
```

### 终端 2: 感知节点

```bash
conda activate locateanything
source ~/eagle/ros_ws/setup_eagle_ros.sh
cd ~/eagle/Embodied
python run/detect_kinect_live_3d.py --ros
```

---

## 二、启动参数

### `kinect_live_3d_viz.launch.py`

| 参数 | 默认值 | 说明 |
|------|--------|------|
| `use_rviz` | `true` | 是否启动 RViz2 |
| `calibration_json` | (自动发现) | 标定 JSON 路径 |

### 指定标定文件

```bash
ros2 launch eagle_bringup kinect_live_3d_viz.launch.py \
  calibration_json:=/path/to/my_calibration.json
```

默认自动搜索 `~/eagle/Embodied/calibration/handeye/**/*_calibration.json`，取最新文件。

### 关闭 RViz（仅发布 Marker）

```bash
ros2 launch eagle_bringup kinect_live_3d_viz.launch.py use_rviz:=false
```

---

## 三、启动后检查

### 话题

```bash
# 检查 ObjectPose 是否到达
ros2 topic echo /eagle/object_pose

# 检查 Marker 是否发布
ros2 topic echo /eagle/object_pose_markers

# 检查相机 FOV
ros2 topic echo /eagle/camera_fov_markers
```

### TF

```bash
# 确认手眼标定 TF 存在
ros2 run tf2_ros tf2_echo base_Link rgb_camera_link
```

### 节点

```bash
ros2 node list
# 预期:
#   /tron_handeye_static_tf
#   /eagle_object_pose_marker_node
#   /eagle_camera_fov_marker_node
#   /rviz2 (如果 use_rviz=true)
```

---

## 四、RViz 布局

`eagle_3d.rviz` 预设显示：

| 显示 | 话题 | 说明 |
|------|------|------|
| Grid | — | `base_Link` 参考网格 |
| TF | — | `base_Link`, `rgb_camera_link`, `camera_color_optical_frame` |
| CameraFov | `/eagle/camera_fov_markers` | 相机视锥体（线框+半透明面） |
| ObjectPoseMarkers | `/eagle/object_pose_markers` | 检测物体球体+标签+射线 |
| DebugImage | `/eagle/debug_image` | 调试图像窗口 |

相机视角：距离 1.8m，pitch 0.8 rad，yaw 0.6 rad。

---

## 五、坐标系模式切换

### base_link 模式（默认/推荐）

使用 `object_pose_marker_base_link.yaml`：
- Fixed Frame = `base_Link`
- 依赖手眼标定 TF（`base_Link` → `rgb_camera_link`）
- Marker 先发布在 `camera_color_optical_frame`，由 TF 自动变换

### world 模式（旧版）

使用 `object_pose_marker.yaml`：
- Fixed Frame = `world`
- 硬编码 `optical_to_world()` 投影
- `camera_height_m=1.525`

切换方式：修改 `kinect_live_3d_viz.launch.py` 中 `marker_config` 变量指向不同的 yaml。

---

## 六、常见问题

| 现象 | 原因 | 解决 |
|------|------|------|
| 找不到标定 JSON | 未完成手眼标定 | 先执行 `tron_handeye_bringup.sh` 完成标定 |
| `publish_eagle_bridge` 导致旋转 90° | handeye JSON 已是光学语义，REP-103 桥多余旋转 | 保持 `publish_eagle_bridge=false` |
| 感知节点无法 import ObjectPoseArray | conda 环境未 source 安装路径 | 先 `source setup_eagle_ros.sh` 再 `conda activate` |
| RViz 看不到 Marker | Marker lifetime 过短（0.8s） | 确认感知节点持续发布 `/eagle/object_pose` |

---

## 七、调试小技巧

### 只启动 Marker（无相机数据）

```bash
# 手动发布一条测试 ObjectPose
ros2 topic pub /eagle/object_pose eagle_interfaces/msg/ObjectPoseArray \
  "{header: {frame_id: 'camera_color_optical_frame'}, objects: [{item: 'test', pose: {position: {x: 0.3, y: 0.1, z: 0.8}}}]}" -1
```

### 查看完整 TF 树

```bash
ros2 run tf2_tools view_frames
# 生成 frames.pdf
```
