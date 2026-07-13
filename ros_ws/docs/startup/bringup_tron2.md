# TRON2 仿真启动指南

> 日期：2026-07-13
> 状态：已实现
> 前置：meshes 软链已创建，ros_ws 已编译
> 安全：仅仿真，不连接真机

---

## 一、快速启动（RViz 双臂仿真）

### 终端 1: 仿真 + RViz

```bash
source ~/eagle/ros_ws/setup_eagle_ros.sh
ros2 launch tron_sim_pkg tron_rviz_sim.launch.py
```

### 终端 2: 发送测试指令

```bash
source ~/eagle/ros_ws/setup_eagle_ros.sh

# 预设位姿
ros2 run tron_sim_pkg tron_send_arm_cmd --preset home --duration 3

# 指定坐标
ros2 run tron_sim_pkg tron_send_arm_cmd --left-x 0.5 --left-y 0.0 --left-z 0.3 --duration 2
```

---

## 二、启动参数

### `tron_rviz_sim.launch.py`

| 参数 | 默认值 | 说明 |
|------|--------|------|
| `use_rviz` | `true` | 是否启动 RViz2 |
| `use_joint_gui` | `false` | 是否启动 joint_state_publisher_gui（手动拖关节调试） |
| `motion_enabled` | `true` | 是否允许机器人运动 |

### 关闭 RViz / 关闭运动

```bash
# 仅运行仿真（不启动 RViz）
ros2 launch tron_sim_pkg tron_rviz_sim.launch.py use_rviz:=false

# 启动但禁用运动（冻结状态）
ros2 launch tron_sim_pkg tron_rviz_sim.launch.py motion_enabled:=false
```

### 手动关节调试

```bash
ros2 launch tron_sim_pkg tron_rviz_sim.launch.py use_joint_gui:=true use_rviz:=true
```

`joint_state_publisher_gui` 提供滑块控制每个关节角度。

---

## 三、启动后检查

### 节点

```bash
ros2 node list
# 预期:
#   /tron_sim_controller
#   /robot_state_publisher
#   /robot_description_server
#   /rviz2 (如果 use_rviz=true)
```

### 话题

```bash
# 关节状态
ros2 topic echo /joint_states

# 末端位姿 Marker
ros2 topic echo /tron/ee_markers

# 目标位姿 Marker
ros2 topic echo /tron/target_markers
```

### TF

```bash
ros2 run tf2_ros tf2_echo base_Link grasper_base_L_Link
```

---

## 四、TronArmCmd 消息格式

```yaml
header:
  stamp: ...
  frame_id: base_Link
left_pose:
  position: {x: 0.5, y: 0.0, z: 0.3}
  orientation: {x: 0.0, y: 0.0, z: 0.0, w: 1.0}
right_pose:
  position: {x: 0.5, y: -0.3, z: 0.3}
  orientation: {x: 0.0, y: 0.0, z: 0.0, w: 1.0}
control_left: true
control_right: false
mode: goto          # goto | track | stop
duration: 3.0       # goto 插值时长（秒）
max_joint_step: 0.0 # 0=默认步长 0.12rad, -1=不限步长
```

### 模式说明

| mode | 行为 |
|------|------|
| `goto` | 目标位置、duration 秒内完成 cosine ease 插值 |
| `track` | 实时追踪目标位置（忽略 duration） |
| `stop` | 保持当前关节角不动 |

### 手动发布

```bash
ros2 topic pub /tron/arm_cmd tron_interfaces/msg/TronArmCmd \
  "{header: {frame_id: 'base_Link'}, left_pose: {position: {x: 0.5, y: 0.1, z: 0.3}, orientation: {w: 1.0}}, control_left: true, control_right: false, mode: 'goto', duration: 2.0, max_joint_step: 0.0}" -1
```

---

## 五、预设位姿

定义在 `tron_sim_pkg/config/tron_sim.yaml`：

| 预设 | 左臂 x/y/z (m) | 右臂 x/y/z (m) | 说明 |
|------|----------------|-----------------|------|
| `home` | 0.40, 0.25, 0.15 | 0.40, -0.25, 0.15 | 初始位 |
| `reach` | 0.55, 0.15, 0.25 | 0.55, -0.15, 0.25 | 前伸 |
| `low` | 0.45, 0.20, 0.05 | 0.45, -0.20, 0.05 | 低位 |

---

## 六、真机镜像（只读）

将真机关节状态镜像到仿真中观察：

```bash
# 先启动仿真
ros2 launch tron_sim_pkg tron_rviz_sim.launch.py

# 终端 2：镜像真机关节（需连接机器人热点）
cd ~/eagle/Embodied
bash tool/mirror_real_to_sim.sh --mode joints
```

### 镜像模式

| 模式 | 发布到 | 精度 |
|------|--------|------|
| `joints` | `/tron/joint_mirror` (JointState) | 最高（直接关节角） |
| `tcp` | `/tron/arm_cmd` (TronArmCmd via IK) | 近似 |

### 打印模式（不发布）

```bash
bash tool/mirror_real_to_sim.sh --print-only
```

仅打印真机关节和 TCP 位姿，不发送任何 ROS 消息。**最安全。**

---

## 七、RViz 布局

`tron_sim.rviz` 预设显示：

| 显示 | 话题/来源 | 说明 |
|------|-----------|------|
| Grid | — | `world` 参考网格 |
| TF | — | 所有 frame 箭头 |
| RobotModel | `/robot_description` | 完整 URDF 机器人模型 (Transient Local) |
| TargetMarkers | `/tron/target_markers` | 目标位姿球体 |
| EEMarkers | `/tron/ee_markers` | FK 计算 TCP 位姿（球+箭头） |

Fixed Frame: `world`

---

## 八、TCP 精度诊断

```bash
conda activate locateanything
source ~/eagle/ros_ws/setup_eagle_ros.sh

# 采样一次
ros2 run tron_sim_pkg tron_compare_tcp_pose

# 持续监控
ros2 run tron_sim_pkg tron_compare_tcp_pose --loop
```

输出格式：
```
Left arm  FK_delta: 2.3mm  SDK_delta: 0.4deg  grasper_err: 0.02rad
Right arm FK_delta: 1.8mm  SDK_delta: 0.3deg  grasper_err: 0.01rad
```

---

## 九、安全注意事项

1. `tron_sim_controller` 的 `sim_only=true` 是硬约束，不可绕过
2. `tron_mirror_real_tcp.py` **只读**，永不发送运动指令到真机
3. 所有命令需要显式指定 `mode`、`duration` 和 `control_left`/`control_right`
4. 关节步长限制 `max_joint_step_rad=0.12 rad`（约 7°/步）
5. 工作空间外目标会被拒绝并打印警告

---

## 十、常见问题

| 现象 | 原因 | 解决 |
|------|------|------|
| 编译报错找不到 meshes | 未创建软链 | `ln -sfn ~/models/limx/.../meshes src/tron_description/meshes` |
| RobotModel 不显示 | `/robot_description` 未收到 | 确认 `robot_description_server` 节点在运行 |
| IK 失败 | 目标在工作空间外 | 检查 `joint_names.yaml` 的工作空间范围 |
| 关节突变 | `max_joint_step_rad` 限制不够 | 减小该值或使用更大的 `duration` |
