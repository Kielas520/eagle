# 常见问题

> 日期：2026-07-13

---

## 编译

### Q: `colcon build` 失败，报找不到 meshes

```
CMake Error: meshes/ directory not found
```

**A:** 创建 meshes 软链：

```bash
ln -sfn ~/models/limx/robot-description/tron2/DACH_TRON2A/meshes \
  ~/eagle/ros_ws/src/tron_description/meshes
```

如果不需要 TRON2 仿真，可只编译指定包：

```bash
colcon build --symlink-install --packages-select eagle_interfaces eagle_viz_pkg eagle_bringup
```

---

## 环境

### Q: `ROS_DISTOR=noetic` 导致 colcon build 失败

```
ROS_DISTOR=noetic 与 Humble 冲突
```

**A:** 从 `~/.bashrc` 中删除 `source /opt/ros/noetic/setup.bash`。或每次启动前运行 `source setup_eagle_ros.sh`（自动清理）。

### Q: conda 环境下 `import eagle_interfaces` 失败

```
ModuleNotFoundError: No module named 'eagle_interfaces'
```

**A:** 先 source ROS 再进入 conda：

```bash
source ~/eagle/ros_ws/setup_eagle_ros.sh
conda activate locateanything
```

### Q: `cv_bridge` 找不到

```
ImportError: No module named cv_bridge
```

**A:** apt 安装：

```bash
sudo apt install ros-humble-cv-bridge
```

---

## 感知

### Q: RViz 看不到物体标记

**A:** 逐步检查：
1. 感知节点是否运行：`ros2 topic echo /eagle/object_pose`
2. Marker 节点是否运行：`ros2 node list | grep object_pose_marker`
3. 手眼 TF 是否存在：`ros2 run tf2_ros tf2_echo base_Link rgb_camera_link`
4. Marker lifetime 默认为 0.8s，确认感知节点持续发布数据

### Q: 物体标注位置严重偏移

**A:** 检查手眼标定：
1. 标定 JSON 是否存在：`ls ~/eagle/Embodied/calibration/handeye/*_calibration.json`
2. `publish_eagle_bridge` 设置是否与标定 JSON 语义匹配
3. 如果 JSON 已是光学/针孔语义，保持 `publish_eagle_bridge=false`

### Q: publish_eagle_bridge=true 导致物体旋转 90°

**A:** handeye JSON 的 camera_frame 已是光学语义，不需要额外的 REP-103 桥接。设置为 `publish_eagle_bridge=false`。

---

## TRON2 仿真

### Q: RViz 中 RobotModel 不显示

**A:** 检查：
1. `robot_description_server` 节点是否运行：`ros2 node list | grep robot_description`
2. `/robot_description` 话题内容：`ros2 topic echo /robot_description --qos-reliability transient_local | head`
3. RViz 是否选中了 RobotModel 显示

### Q: IK 求解失败（目标在位姿外）

```
[WARN] target unreachable
```

**A:** 检查工作空间限制：
- `joint_names.yaml` 中的 `workspace_limits`
- 确保目标位姿在 `base_Link` 坐标系下
- 确认左右臂选择正确

### Q: 仿真关节突然跳跃

**A:** 调整参数：
- 增大 `duration`（让运动更慢）
- 减小 `max_joint_step_rad`
- 检查是否频繁发送 arm_cmd

---

## 手眼标定

### Q: ArUco 检测不到标记

**A:** 
1. 确认 Kinect 彩色图已发布：`ros2 topic hz /rgb/image_raw`
2. 检查标记尺寸参数 `marker_size` 是否正确（默认 0.10m）
3. 确认相机视野内可见完整 ArUco
4. 检查 OpenCV 版本 ≥ 4.7

### Q: 标定采样时左右不一致

**A:**
1. 检查 `tron_tcp_pose_publisher` 的 `arm` 参数
2. ArUco 固定在哪条臂上 = 采样哪条臂的数据
3. 确保 `source` 模式返回的位姿准确（推荐 `sdk_pose`）

---

## Kinect

### Q: 无法检测到 Azure Kinect

**A:**
1. 检查 USB 连接和 `libk4a1.4-dev` 安装：
   ```bash
   dpkg -s libk4a1.4-dev
   ```
2. 检查设备权限：
   ```bash
   sudo cp scripts/99-k4a.rules /etc/udev/rules.d/
   sudo udevadm control --reload-rules && sudo udevadm trigger
   ```
3. 使用 pyk4a 备选：
   ```bash
   python -c "import pyk4a; print(pyk4a.PyK4A().device_count)"
   ```

### Q: `install_kinect_ros_driver.sh` 下载失败

**A:** 脚本有 GitHub 镜像回退（ghproxy），如果都失败：
1. 手动 clone `https://github.com/microsoft/Azure_Kinect_ROS_Driver` (humble-devel 分支)
2. 放到 `~/Azure_Kinect_ROS_Driver`
3. 按该仓库 README 编译

---

## 迁移 / 升级

### Q: 从 Ubuntu 20.04 + ROS1 升级后 colcon 报错

**A:** 主要原因：`CMAKE_PREFIX_PATH` 残留 noetic 路径。
- `setup_eagle_ros.sh` 会自动清理
- 检查 `~/.bashrc` 中 `source /opt/ros/noetic/setup.bash` 是否已删除
