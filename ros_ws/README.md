# Eagle ROS2 工作空间

参考 Magpie 项目，将 LocateAnything Kinect 3D 检测接入 ROS2。

## 快速开始

```bash
# 编译
source /opt/ros/humble/setup.bash
cd ~/eagle/ros_ws
colcon build --symlink-install
source setup_eagle_ros.sh

# 终端 1：RViz
ros2 launch eagle_bringup kinect_live_3d_viz.launch.py

# 终端 2：感知（conda 环境）
conda activate locateanything
source ~/eagle/ros_ws/setup_eagle_ros.sh
cd ~/eagle/Embodied
python run/detect_kinect_live_3d.py --ros
```

环境检查：`bash ~/eagle/ros_ws/scripts/check_env.sh`

详细说明见 [Embodied/document/ROS_DEPLOY.md](../Embodied/document/ROS_DEPLOY.md)。

## 包列表

| 包 | 说明 |
|----|------|
| `eagle_interfaces` | ROS2 自定义消息 |
| `eagle_viz_pkg` | RViz Marker + 相机 TF |
| `eagle_bringup` | Launch 与 RViz 配置 |
| `tron_interfaces` | TRON2 `TronArmCmd` 消息 |
| `tron_description` | TRON2 仿真 URDF |
| `tron_sim_pkg` | RViz 双臂 IK 仿真 |
| `tron_handeye_pkg` | TRON2 手眼标定（只读 TCP + 静态 TF） |

TRON2 仿真详见 [Embodied/document/TRON_SIM.md](../Embodied/document/TRON_SIM.md)。  
TRON2 手眼标定详见 [Embodied/document/TRON_HANDEYE.md](../Embodied/document/TRON_HANDEYE.md)。

**快速体验（RViz 双臂仿真）**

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

编译 TRON 包前请创建 meshes 软链：

```bash
ln -sfn ~/models/limx/robot-description/tron2/DACH_TRON2A/meshes \
  ~/eagle/ros_ws/src/tron_description/meshes
```
