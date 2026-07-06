# Eagle ROS2 工作空间

参考 Magpie 项目，将 LocateAnything Kinect 3D 检测接入 ROS2。

## 快速开始

```bash
# 编译
source /opt/ros/humble/setup.bash
cd ~/eagle/ros_ws
colcon build --symlink-install
source install/setup.bash

# 终端 1：RViz
ros2 launch eagle_bringup kinect_live_3d_viz.launch.py

# 终端 2：感知（conda 环境）
conda activate locateanything
cd ~/eagle/Embodied
python detect_kinect_live_3d.py --ros
```

详细说明见 [Embodied/document/ROS_DEPLOY.md](../Embodied/document/ROS_DEPLOY.md)。

## 包列表

| 包 | 说明 |
|----|------|
| `eagle_interfaces` | ROS2 自定义消息 |
| `eagle_viz_pkg` | RViz Marker + 相机 TF |
| `eagle_bringup` | Launch 与 RViz 配置 |
