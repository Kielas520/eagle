# 变更日志

> 项目：Eagle ROS2 工作空间
> 环境：Ubuntu 22.04 + ROS2 Humble

---

## 一、包开发状态总览

| 包 | 状态 | 说明 |
|----|------|------|
| `eagle_interfaces` | 稳定 | 消息定义完成，ObjectPose + ObjectPoseArray |
| `eagle_viz_pkg` | 稳定 | 可视化节点完成：物体标注、视锥体、坐标系 |
| `eagle_bringup` | 稳定 | 感知管道启动完成 |
| `tron_interfaces` | 稳定 | TronArmCmd 消息定义完成 |
| `tron_description` | 稳定 | URDF + joint_names 完成 |
| `tron_sim_pkg` | 稳定 | IK 控制器、CLI 工具、真机桥接完成 |
| `tron_handeye_pkg` | 稳定 | 手眼标定全流程完成 |

**总计：7 个包全部达到稳定状态。0 个 C++ 文件，全部 Python + CMake。**

---

## 二、功能清单

### Eagle 感知

- [x] 自定义 ROS2 消息 (ObjectPose, ObjectPoseArray)
- [x] 物体 3D 位姿 RViz 可视化（球体 + 标签 + 射线）
- [x] 相机视锥体可视化 (FOV frustum)
- [x] 双坐标系模式 (base_link / world)
- [x] 传送带追踪目标
- [x] handeye static TF 发布
- [x] REP-103 光学桥接 (publish_eagle_bridge)
- [x] 自动发现最新标定 JSON
- [x] Kinect 直连备选 (pyk4a publisher)

### TRON2 仿真

- [x] 完整 16-DOF URDF 模型
- [x] URDF 解析 + FK/IK 求解器
- [x] 双臂 IK 仿真控制器
- [x] goto / track / stop 三种模式
- [x] cosine ease 插值
- [x] 工作空间限制 + 关节步长限制
- [x] CLI 指令发送工具
- [x] 真机 WebSocket 状态镜像 (joints / tcp / print-only)
- [x] TCP FK vs SDK 精度诊断
- [x] 预设位姿 (home / reach / low)
- [x] joint_state_publisher_gui 手动调试
- [x] robot_description Transient Local 发布

### 手眼标定

- [x] ArUco 位姿检测 (OpenCV ≥ 4.7)
- [x] TCP 位姿发布 (3 种数据源)
- [x] eye-to-hand 标定采样 + 计算
- [x] 交互式标定 (Enter/d/q)
- [x] 标定 JSON 输出
- [x] 统一配置文件 (114行)

### 运维

- [x] 环境设置脚本 (setup_eagle_ros.sh)
- [x] 环境检查脚本 (check_env.sh)
- [x] 依赖安装脚本 (install_deps.sh)
- [x] 手眼依赖安装 (install_handeye_deps.sh)
- [x] Kinect 驱动安装 (install_kinect_ros_driver.sh)
- [x] ROS1 noetic 残留自动清理
- [x] conda + ROS 联合环境支持

---

## 三、未来可能扩展

| 方向 | 说明 |
|------|------|
| 真机 MoveP 控制 | 当前仅仿真/只读，扩展到发送 MoveP 指令到真机 SDK |
| 视觉伺服 | 将感知结果反馈到 arm_cmd |
| 抓取规划 | 基于检测物体位姿的运动规划 |
| 多相机支持 | 多视角联合标定与感知 |
| 性能优化 | scipy IK → 解析 IK / JAX 加速 |
