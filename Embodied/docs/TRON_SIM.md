# TRON2 RViz 仿真指南

双臂 **grasper_base_L/R_Link** 末端位姿仿真（不发真机指令）。  
Gazebo 依赖 `tron2_gazebo` 暂未接入；当前用 **RViz + IK** 验证 `/tron/arm_cmd` 链路。

---

## 1. 架构

```
真机 WebSocket 只读关节
    → mirror_real_to_sim.sh（Embodied/tool/）
    → tron_mirror_real_tcp
         ├─ --mode joints → /tron/joint_mirror → /joint_states（精确镜像）
         └─ --mode tcp    → FK → /tron/arm_cmd → IK → /joint_states

/tron/arm_cmd (TronArmCmd)
    → tron_sim_controller  (IK + 关节插值 + 安全限幅)
    → /joint_states
    → robot_state_publisher → TF → RViz RobotModel
```

| 项 | 值 |
|----|-----|
| 基座 | `world` → `base_Link`（固定） |
| 末端 | `grasper_base_L_Link` / `grasper_base_R_Link`（对齐 SDK MoveP） |
| 可控关节 | 16（左7 + 右7 + 头2） |
| 真机 | **不连接**；`sim_only=true` |

---

## 2. 一次性准备

```bash
# meshes 软链（若尚未创建）
ln -sfn ~/models/limx/robot-description/tron2/DACH_TRON2A/meshes \
  ~/eagle/ros_ws/src/tron_description/meshes

# URDF mesh 必须指向 tron_description（不能是 robot_description）
grep 'package://tron_description/meshes/' \
  ~/eagle/ros_ws/src/tron_description/urdf/tron2_sim.urdf | head -1

# ROS 依赖（首次）
bash ~/eagle/ros_ws/scripts/install_deps.sh

# 编译（请用系统 Python，避免 conda 干扰 rosidl）
bash --noprofile --norc -c '
  source /opt/ros/humble/setup.bash
  cd ~/eagle/ros_ws
  colcon build --symlink-install \
    --packages-select tron_interfaces tron_description tron_sim_pkg \
    --cmake-args -DPython3_EXECUTABLE=/usr/bin/python3
'
source ~/eagle/ros_ws/setup_eagle_ros.sh
```

---

## 3. 启动 RViz 仿真

**终端 1**

```bash
source ~/eagle/ros_ws/setup_eagle_ros.sh
ros2 launch tron_sim_pkg tron_rviz_sim.launch.py
```

**终端 2** — 发送测试末端指令

```bash
source ~/eagle/ros_ws/setup_eagle_ros.sh

# 回到初始姿态附近
ros2 run tron_sim_pkg tron_send_arm_cmd --preset home --duration 2

# 前伸一点
ros2 run tron_sim_pkg tron_send_arm_cmd --preset reach --duration 2

# 低位（SDK 工作空间内）
ros2 run tron_sim_pkg tron_send_arm_cmd --preset low --duration 3
```

RViz 中蓝色/橙色球体为左右臂目标位置。

**终端 3（可选）** — 真机当前姿态 → 仿真镜像（需连机器人热点，只读）

脚本：`Embodied/tool/mirror_real_to_sim.sh`  
自动 `conda activate locateanything` + `source ~/eagle/ros_ws/setup_eagle_ros.sh`，用 **conda 的 `python`** 运行 `tron_mirror_real_tcp`（同时需要 `websocket-client` 与 `rclpy`；勿直接用 `ros2 run`，系统 Python 无 websocket）。

```bash
cd ~/eagle/Embodied

# 仅打印真机 TCP（grasper_base_* @ base_Link），可不启动 RViz
bash scripts/robot/mirror_real_to_sim.sh --print-only

# 精确镜像（推荐）：真机关节角 → /tron/joint_mirror → RViz
# 需终端 1 已启动 tron_rviz_sim.launch.py
bash scripts/robot/mirror_real_to_sim.sh --mode joints

# TCP 方式：FK 后发 /tron/arm_cmd（经仿真 IK，可能有偏差）
bash scripts/robot/mirror_real_to_sim.sh --mode tcp --duration 2
```

| 模式 | Topic | 说明 |
|------|-------|------|
| `--print-only` | 无 | 只读真机 + URDF FK，打印关节/TCP |
| `--mode joints` | `/tron/joint_mirror` | **推荐**，关节角 1:1 镜像 |
| `--mode tcp` | `/tron/arm_cmd` | FK 末端位姿，经 IK；设 `max_joint_step=-1` 一次到位 |

> **tcp 模式说明**：控制器默认 `max_joint_step_rad=0.12`（安全限幅）。镜像脚本会发 `max_joint_step=-1`，否则肘关节等大角度变化每步只动 0.12 rad，RViz 几乎看不出变化。精确镜像仍推荐 `--mode joints`。

环境变量：`ROBOT_IP`（默认 `10.192.1.2`）、`ACCID`（默认 `DACH_TRON2A_130`）。

### RViz 必设项（坐标系堆叠时检查）

| 设置项 | 正确值 | 说明 |
|--------|--------|------|
| **Global Options → Fixed Frame** | `world` | 必须为仿真根坐标系 |
| **RobotModel → Description Topic** | `/robot_description` | 与 launch 发布一致 |
| **TF → Marker Scale** | `0.08` 左右 | 过大时轴会像叠在一起 |
| **TF → Show Names** | 可关 | 减少满屏 frame 名 |

左侧 Displays 勾选建议：

1. **Grid** — Reference Frame = `world`
2. **RobotModel** — 应看到完整双臂；若灰色无模型，检查 meshes 软链是否创建
3. **TF** — 显示 `world`、`base_Link`、`grasper_base_L_Link`、`grasper_base_R_Link` 坐标轴与名称
4. **TCPMarkers** — `/tron/ee_markers`，当前 TCP 球体 + 方向箭头 + 文字标签（`base_Link` 系）
5. **TargetMarkers** — `/tron/target_markers`，`arm_cmd` 目标球体（仅发指令后出现）

### 无关 TF 警告（可忽略）

若 Status 出现 `left_color_frame`、`top_color_frame`、`right_color_frame` 等：

- 这些 **不在** `tron2_sim.urdf` 里（本机 URDF 只有 `d435_Link` 等）
- 通常来自**其他 ROS 节点**（多相机/Kinect/RealSense 驱动）往 `/tf` 发布了孤立 frame
- **不影响** TRON 双臂仿真；IK 日志 `IK ok` 即表示仿真正常

排查：

```bash
ros2 node list
ros2 topic info /tf -v
# 关掉其他 launch（如 Kinect 感知、其他 RViz）
```

仅跑仿真时建议只开 `tron_rviz_sim.launch.py` 一个 launch。

验证 TF 树（仅看 TRON2）：

```bash
ros2 run tf2_tools view_frames   # 根节点 world，含 grasper_base_* 即可
ros2 run tf2_ros tf2_echo world grasper_base_L_Link
```

---

## 4. 消息格式

`tron_interfaces/TronArmCmd`：

| 字段 | 说明 |
|------|------|
| `left_pose` / `right_pose` | `base_Link` 下位姿（与 `request_movep` 一致） |
| `control_left` / `control_right` | 是否控制该臂 |
| `mode` | `goto`（插值）/ `track` / `stop` |
| `duration` | `goto` 插值秒数 |
| `max_joint_step` | `0`=节点默认（0.12 rad）；`-1`=不限步长（真机 FK 镜像用） |

手动发布示例：

```bash
ros2 topic pub --once /tron/arm_cmd tron_interfaces/msg/TronArmCmd \
  "{header: {frame_id: base_Link}, \
    left_pose: {position: {x: 0.40, y: 0.20, z: -0.45}, orientation: {w: 1.0}}, \
    right_pose: {position: {x: 0.40, y: -0.20, z: -0.45}, orientation: {w: 1.0}}, \
    control_left: true, control_right: true, mode: goto, duration: 2.0}"
```

---

## 5. 安全机制

| 机制 | 说明 |
|------|------|
| `sim_only=true` | 控制器拒绝非仿真后端 |
| 无 WebSocket | 不调用 `request_movep` / 夹爪控制 |
| `motion_enabled` | launch 可设 `false` 冻结模型 |
| `max_joint_step_rad` | 单次 IK 关节步长上限（默认 0.12 rad） |
| `enforce_sdk_workspace` | 默认 **关**；真机对接前可开，按 SDK MoveP 限位过滤 |

---

## 6. 包说明

| 包 | 路径 |
|----|------|
| `tron_description` | `urdf/tron2_sim.urdf`、`config/joint_names.yaml` |
| `tron_interfaces` | `msg/TronArmCmd.msg` |
| `tron_sim_pkg` | 控制器、launch、RViz 配置、`tron_mirror_real_tcp` |

---

## 7. 后续

- [ ] 手眼标定：`base_Link` ↔ Kinect `camera_color_optical_frame`
- [ ] 感知对接：`/eagle/object_pose` → 抓取位姿 → `/tron/arm_cmd`
- [ ] Gazebo：补齐 `tron2_gazebo` 或 MuJoCo 桥接
- [ ] 真机：`tron_control_node` 将同一 Topic 转为 WebSocket `request_movep`

相关：[TRON2.md](../../Embodied/docs/TRON2.md) · [ROS_DEPLOY.md](../../Embodied/docs/ROS_DEPLOY.md)
