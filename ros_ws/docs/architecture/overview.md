# Eagle ROS2 全栈架构总览

> 日期：2026-07-13
> 状态：已实现
> 环境：Ubuntu 22.04 + ROS2 Humble

---

## 一、包依赖关系

```
eagle_interfaces (msg)
    ├── ObjectPose.msg
    └── ObjectPoseArray.msg
         │
         ▼
eagle_viz_pkg ───────────────────── tron_interfaces (msg)
    │  object_pose_marker_node           │  TronArmCmd.msg
    │  world_frame_node                  │
    │  camera_fov_marker_node            ▼
    │  camera_static_tf_node        tron_description
    │                                    │  tron2_sim.urdf
    ▼                                    │  joint_names.yaml
eagle_bringup                            │
    │  kinect_live_3d_viz.launch.py      ▼
    │  eagle_3d.rviz                tron_sim_pkg
    │                                    │  tron_sim_controller
    ▼                                    │  urdf_arm_chain.py
tron_handeye_pkg                         │  tron_send_arm_cmd
    │  tron_tcp_pose_publisher           │  tron_mirror_real_tcp
    │  handeye_static_tf_node            │  robot_description_server
    │  tron_handeye_calibration_node     │  tron_compare_tcp_pose
    │  tron_aruco_pose_node              │  tron_ws_joints.py
    │  kinect_pyk4a_publisher            │
                                         ▼
                                    tron_sim_pkg 依赖 tron_description
                                    tron_handeye_pkg 依赖 tron_description + tron_sim_pkg

eagle_bringup 依赖 eagle_viz_pkg + eagle_interfaces + tron_handeye_pkg
eagle_viz_pkg 依赖 eagle_interfaces
```

---

## 二、两大子系统

| 子系统 | 包 | 功能 | 状态 |
|--------|----|------|------|
| **Eagle 感知** | `eagle_interfaces`, `eagle_viz_pkg`, `eagle_bringup` | 接收 LocateAnything 3D 检测结果，在 RViz 可视化物体位姿 | 已实现 |
| **TRON2 仿真 + 标定** | `tron_interfaces`, `tron_description`, `tron_sim_pkg`, `tron_handeye_pkg` | 双臂机器人 URDF 建模、IK 仿真控制、手眼标定管道 | 已实现 |

---

## 三、数据流

### 3.1 Eagle 感知管道

```
LocateAnything (conda)
    │  发布 ObjectPoseArray 到 /eagle/object_pose
    ▼
eagle_viz_pkg / object_pose_marker_node
    │  订阅 /eagle/object_pose
    │  发布 MarkerArray 到 /eagle/object_pose_markers
    │  坐标系：base_Link（通过手眼 TF 变换）
    ▼
RViz2 (eagle_3d.rviz)
    │  Fixed Frame = base_Link
    │  显示：ObjectPoseMarkers, CameraFov, DebugImage
    ▼
tron_handeye_pkg / handeye_static_tf_node
    │  读取 calibration JSON
    │  发布 base_Link → rgb_camera_link 静态 TF
```

### 3.2 TRON2 仿真管道

```
CLI / mirror
    │  发布 TronArmCmd 到 /tron/arm_cmd
    ▼
tron_sim_controller
    │  IK (scipy least_squares)
    │  发布 /joint_states → robot_state_publisher → TF
    │  发布 /tron/target_markers + /tron/ee_markers
    ▼
RViz2 (tron_sim.rviz)
    │  Fixed Frame = world
    │  显示：RobotModel, TargetMarkers, EEMarkers
```

### 3.3 手眼标定管道

```
Azure Kinect → /rgb/image_raw + /rgb/camera_info
    │           │
    ▼           ▼
tron_aruco_pose_node ←──────── camera_info
    │  发布 /aruco_single/pose (rgb_camera_link)
    │
tron_tcp_pose_publisher
    │  发布 /end_pose (base_Link)
    ▼
tron_handeye_calibration_node
    │  收集 pose 对 → 计算 eye-to-hand
    │  输出 *_calibration.json
    ▼
handeye_static_tf_node
    │  发布 base_Link → rgb_camera_link 静态 TF
```

---

## 四、ROS2 话题清单

| 话题 | 类型 | 方向 | 用途 |
|------|------|------|------|
| `/eagle/object_pose` | `ObjectPoseArray` | 感知 → viz | LocateAnything 3D 检测结果 |
| `/eagle/object_pose_markers` | `MarkerArray` | viz → RViz | 物体位姿可视化球体/标签/射线 |
| `/eagle/camera_fov_markers` | `MarkerArray` | viz → RViz | 相机视锥体可视化 |
| `/eagle/camera_info` | `CameraInfo` | 任意 → viz | 相机内参（FOV 计算） |
| `/eagle/debug_image` | `Image` | 任意 → RViz | 调试显示 |
| `/tron/arm_cmd` | `TronArmCmd` | CLI/mirror → sim | 双臂末端运动指令 |
| `/tron/target_markers` | `MarkerArray` | sim → RViz | 目标位姿球体 |
| `/tron/ee_markers` | `MarkerArray` | sim → RViz | FK 计算得到的 TCP 位姿 |
| `/tron/joint_mirror` | `JointState` | mirror → sim | 真机关节状态镜像 |
| `/joint_states` | `JointState` | sim → RSP | 仿真关节状态 |
| `/robot_description` | `String` | server → RViz | URDF（Transient Local） |
| `/end_pose` | `PoseStamped` | TCP pub → calib | 机器人末端位姿 |
| `/aruco_single/pose` | `PoseStamped` | aruco → calib | ArUco 标记位姿 |
| `/rgb/image_raw` | `Image` | Kinect → aruco | 彩色图像 |
| `/rgb/camera_info` | `CameraInfo` | Kinect → aruco | 相机内参 |

---

## 五、源码包清单

| 包 | 类型 | 文件数 | 关键文件 |
|----|------|--------|----------|
| `eagle_interfaces` | ament_cmake | 4 | `ObjectPose.msg`, `ObjectPoseArray.msg` |
| `eagle_viz_pkg` | ament_python | 10 | `object_pose_marker_node.py` (374行), `camera_fov_marker_node.py`, `world_frame_node.py` |
| `eagle_bringup` | ament_cmake | 4 | `kinect_live_3d_viz.launch.py` (140行), `eagle_3d.rviz` |
| `tron_interfaces` | ament_cmake | 3 | `TronArmCmd.msg` |
| `tron_description` | ament_cmake | 5 | `tron2_sim.urdf` (580行), `joint_names.yaml` |
| `tron_sim_pkg` | ament_python | 11 | `tron_sim_controller_node.py` (354行), `urdf_arm_chain.py` (268行), `tron_mirror_real_tcp.py`, `tron_send_arm_cmd.py` |
| `tron_handeye_pkg` | ament_python | 10 | `handeye_static_tf_node.py` (101行), `tron_handeye_calibration_node.py` (225行), `tron_aruco_pose_node.py` (178行), `kinect_pyk4a_publisher.py` (246行) |

**总计：7 个 ROS2 包，约 47 个源文件，0 个 C++ 文件（全部 Python / CMake 接口）。**

---

## 六、外部依赖

| 依赖 | 来源 | 用途 |
|------|------|------|
| ROS2 Humble | apt | 核心框架 |
| `handeye_calibration` | `~/handeye_calibration` | 手眼标定算法库 |
| `azure_kinect_ros_driver` | `~/Azure_Kinect_ROS_Driver` | Kinect 驱动 |
| TRON2 meshes | `~/models/limx/robot-description/tron2/DACH_TRON2A/meshes` (symlink) | URDF 网格资产 |
| `locateanything` conda env | conda | pyk4a, OpenCV, websocket-client 等 |
| `scipy`, `numpy` | apt | IK 数值求解 |
| `websocket-client` | pip | 真机 WebSocket 连接 |

---

## 七、相关文档

- [Eagle 感知管道架构](eagle_pipeline.md)
- [TRON2 仿真架构](tron2_simulation.md)
- [手眼标定架构](handeye_calibration.md)
- [安装指南](../setup/installation.md)
- [环境配置](../setup/environment.md)
- [Eagle 感知启动](../startup/bringup_eagle.md)
- [TRON2 仿真启动](../startup/bringup_tron2.md)
