# Eagle ROS2 工作空间

> 将 LocateAnything 3D 检测接入 ROS2 生态，提供 Eagle 感知可视化与 TRON2 双臂机器人仿真。
> 环境：Ubuntu 22.04 + ROS2 Humble

---

## 文档索引

| 文档 | 说明 |
|------|------|
| [全栈架构总览](docs/architecture/overview.md) | 包依赖关系、数据流、话题清单、外部依赖 |
| [Eagle 感知管道架构](docs/architecture/eagle_pipeline.md) | 坐标系约定、节点参数、启动流程 |
| [TRON2 仿真架构](docs/architecture/tron2_simulation.md) | URDF 模型、IK 求解器、控制器、真机桥接 |
| [手眼标定架构](docs/architecture/handeye_calibration.md) | 标定管道、ArUco 检测、TCP 发布、备选 pyk4a |
| [安装指南](docs/setup/installation.md) | 一键安装、编译、环境检查、手动依赖参考 |
| [环境配置](docs/setup/environment.md) | Shell 初始化、conda 集成、ROS1 残留清理、IDE 配置 |
| [Eagle 感知启动](docs/startup/bringup_eagle.md) | 快速启动、参数说明、调试技巧、常见问题 |
| [TRON2 仿真启动](docs/startup/bringup_tron2.md) | 快速启动、指令格式、预设位姿、真机镜像 |
| [变更日志](docs/dev_log/CHANGELOG.md) | 功能清单、开发状态、未来扩展 |
| [FAQ](docs/trouble/faq.md) | 编译、环境、感知、仿真、标定、Kinect 常见问题 |
| [归档索引](docs/archive/README.md) | 历史文档（当前版本暂无归档） |

---

## 包列表

| 包 | 类型 | 说明 |
|----|------|------|
| `eagle_interfaces` | ament_cmake | 自定义消息：`ObjectPose.msg`, `ObjectPoseArray.msg` |
| `eagle_viz_pkg` | ament_python | RViz 可视化：物体位姿 Marker、相机 FOV 视锥体、坐标系 TF |
| `eagle_bringup` | ament_cmake | Launch 启动 + RViz 配置 |
| `tron_interfaces` | ament_cmake | TRON2 消息：`TronArmCmd.msg` |
| `tron_description` | ament_cmake | TRON2 16-DOF URDF 模型 + 关节配置 |
| `tron_sim_pkg` | ament_python | 双臂 IK 仿真控制器、CLI 工具、真机镜像桥接 |
| `tron_handeye_pkg` | ament_python | 手眼标定：ArUco 检测、TCP 发布、标定采样、静态 TF |

---

## 快速开始

### 编译

```bash
source /opt/ros/humble/setup.bash

# TRON2 仿真需要 meshes 软链（仅 Eagle 感知可跳过）
ln -sfn ~/models/limx/robot-description/tron2/DACH_TRON2A/meshes \
  ~/eagle/ros_ws/src/tron_description/meshes

cd ~/eagle/ros_ws
colcon build --symlink-install
source setup_eagle_ros.sh
```

### 环境检查

```bash
bash ~/eagle/ros_ws/scripts/check_env.sh
```

---

## 典型用例

### Eagle 3D 感知可视化

```bash
# 终端 1：RViz
source ~/eagle/ros_ws/setup_eagle_ros.sh
ros2 launch eagle_bringup kinect_live_3d_viz.launch.py

# 终端 2：感知
conda activate locateanything
source ~/eagle/ros_ws/setup_eagle_ros.sh
cd ~/eagle/Embodied
python run/detect_kinect_live_3d.py --ros
```

详见：[Eagle 感知启动指南](docs/startup/bringup_eagle.md)

### TRON2 RViz 双臂仿真

```bash
# 终端 1
source ~/eagle/ros_ws/setup_eagle_ros.sh
ros2 launch tron_sim_pkg tron_rviz_sim.launch.py

# 终端 2 — 测试末端指令
source ~/eagle/ros_ws/setup_eagle_ros.sh
ros2 run tron_sim_pkg tron_send_arm_cmd --preset low --duration 3

# 终端 3（可选）— 真机姿态镜像（需连机器人热点）
cd ~/eagle/Embodied
bash tool/mirror_real_to_sim.sh --print-only
bash tool/mirror_real_to_sim.sh --mode joints
```

详见：[TRON2 仿真启动指南](docs/startup/bringup_tron2.md)

---

## 脚本清单

| 脚本 | 用途 |
|------|------|
| `setup_eagle_ros.sh` | 环境初始化（每终端须 source） |
| `scripts/check_env.sh` | 环境可用性检查 |
| `scripts/install_deps.sh` | 安装核心 ROS2 依赖 |
| `scripts/install_handeye_deps.sh` | 安装手眼标定依赖 |
| `scripts/install_kinect_ros_driver.sh` | 安装 Azure Kinect ROS 驱动 |

---

## 相关链接

- [LocateAnything / Embodied 文档](../Embodied/README.md)
- [ROS 部署说明](../Embodied/document/ROS_DEPLOY.md)
- [TRON2 仿真说明（Embodied）](../Embodied/document/TRON_SIM.md)
- [TRON2 手眼标定说明（Embodied）](../Embodied/document/TRON_HANDEYE.md)
