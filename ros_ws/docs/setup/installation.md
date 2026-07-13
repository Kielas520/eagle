# 安装指南

> 日期：2026-07-13
> 状态：已实现
> 环境：Ubuntu 22.04 + ROS2 Humble

---

## 一、环境要求

| 组件 | 版本 | 说明 |
|------|------|------|
| Ubuntu | 22.04 | 必须 |
| ROS2 | Humble | apt 安装 |
| Python | >= 3.10 | 系统自带 |
| conda | 任意 | 用于 `locateanything` 环境 |
| GPU | NVIDIA | LocateAnything 推理 |
| Azure Kinect | DK | 3D 感知输入 |

---

## 二、一键安装

### Step 1: 系统依赖

```bash
bash ~/eagle/ros_ws/scripts/install_deps.sh
```

安装内容：
- `ros-humble-rviz2`, `ros-humble-cv-bridge`, `ros-humble-tf2-ros`
- `ros-humble-visualization-msgs`, `ros-humble-robot-state-publisher`
- `ros-humble-joint-state-publisher`, `ros-humble-xacro`
- `python3-scipy`, `python3-yaml`, `python3-colcon-common-extensions`

### Step 2: 手眼标定依赖（如需要 TRON2）

```bash
bash ~/eagle/ros_ws/scripts/install_handeye_deps.sh
```

额外安装：
- `python3-opencv`, `python3-transforms3d`
- `ros-humble-tf-transformations`
- `websocket-client` (pip)

### Step 3: Kinect ROS 驱动（如需要手眼标定 / 3D 感知）

```bash
bash ~/eagle/ros_ws/scripts/install_kinect_ros_driver.sh
```

克隆并编译 `Azure_Kinect_ROS_Driver` 到 `~/Azure_Kinect_ROS_Driver`。

---

## 三、编译 Eagle ROS 工作空间

### 前置条件

1. **TRON2 meshes 软链**（如需 TRON2 仿真）

```bash
ln -sfn ~/models/limx/robot-description/tron2/DACH_TRON2A/meshes \
  ~/eagle/ros_ws/src/tron_description/meshes
```

2. **handeye_calibration**（如需手眼标定）

```bash
# 需要手动编译到 ~/handeye_calibration
```

### 编译

```bash
source /opt/ros/humble/setup.bash
cd ~/eagle/ros_ws
colcon build --symlink-install
```

`--symlink-install` 使 Python 文件修改后无需重新编译。

### 验证

```bash
source ~/eagle/ros_ws/setup_eagle_ros.sh
ros2 pkg list | grep -E "eagle|tron"
```

预期输出：
```
eagle_bringup
eagle_interfaces
eagle_viz_pkg
tron_description
tron_handeye_pkg
tron_interfaces
tron_sim_pkg
```

---

## 四、环境初始化

每个使用 Eagle ROS 的终端都需要：

```bash
source ~/eagle/ros_ws/setup_eagle_ros.sh
```

该脚本自动：
1. 清除 ROS1 noetic 残留环境变量
2. 清除 `CMAKE_PREFIX_PATH` 中的 noetic 路径
3. Source `/opt/ros/humble/setup.bash`
4. Source `ros_ws/install/setup.bash`
5. 设置 `ROS_DOMAIN_ID=0`

---

## 五、环境检查

```bash
bash ~/eagle/ros_ws/scripts/check_env.sh
```

检查项：
- Ubuntu 22.04
- ROS2 Humble 安装
- ROS1 残留检测
- 编译工具（colcon, rosdep, python3）
- 核心 ROS 包（rviz2, cv_bridge, tf2_ros 等）
- eagle ros_ws 编译状态
- 系统 Python rclpy 可用性
- conda `locateanything` 与 eagle_interfaces 集成
- `ROS_DISTRO` 环境变量

---

## 六、手动安装参考

如果一键脚本失败，以下是完整的依赖列表：

| 包 | 安装命令 |
|----|----------|
| ROS2 Humble 基础 | 参考 [ROS2 官方安装指南](https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debians.html) |
| rviz2 及插件 | `sudo apt install ros-humble-rviz2 ros-humble-rviz-default-plugins` |
| cv_bridge | `sudo apt install ros-humble-cv-bridge` |
| tf2 | `sudo apt install ros-humble-tf2-ros ros-humble-tf2-geometry-msgs` |
| robot_state_publisher | `sudo apt install ros-humble-robot-state-publisher` |
| joint_state_publisher | `sudo apt install ros-humble-joint-state-publisher ros-humble-joint-state-publisher-gui` |
| xacro | `sudo apt install ros-humble-xacro` |
| image_transport | `sudo apt install ros-humble-image-transport` |
| camera_info_manager | `sudo apt install ros-humble-camera-info-manager` |
| transformations | `sudo apt install ros-humble-tf-transformations python3-transforms3d` |
| scipy / numpy | `sudo apt install python3-scipy python3-numpy` |
| opencv | `sudo apt install python3-opencv` |
| colcon | `sudo apt install python3-colcon-common-extensions` |
| rosdep | `sudo apt install python3-rosdep` |
| websocket-client | `python3 -m pip install --user websocket-client` |
