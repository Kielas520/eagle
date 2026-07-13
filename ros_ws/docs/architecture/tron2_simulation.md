# TRON2 仿真架构

> 日期：2026-07-13
> 状态：已实现
> 相关包：`tron_interfaces`, `tron_description`, `tron_sim_pkg`

---

## 一、概述

TRON2 仿真子系统提供：
- 完整的 16-DOF 双臂人形机器人 URDF 模型
- 基于 scipy 数值 IK 的 RViz 仿真控制器
- 真机→仿真状态镜像桥接
- CLI 指令发送与 TCP 精度诊断工具

---

## 二、架构总览

```
                    ┌──────────────────────┐
                    │   TronArmCmd          │
                    │   topic: /tron/arm_cmd│
                    │   (CLI | mirror)      │
                    └──────────┬───────────┘
                               │
              ┌────────────────┼────────────────┐
              │                │                │
              ▼                ▼                ▼
    ┌─────────────┐  ┌─────────────┐  ┌─────────────────┐
    │ tron_send   │  │ tron_mirror │  │ tron_compare    │
    │ _arm_cmd.py │  │ _real_tcp.py│  │ _tcp_pose.py    │
    │ (预设/xyz)  │  │ (WebSocket) │  │ (FK vs SDK)     │
    └─────────────┘  └──────┬──────┘  └─────────────────┘
                            │ 真机关节 → /tron/joint_mirror
                            │ 或 /tron/arm_cmd (TCP IK 模式)
                            ▼
              ┌──────────────────────────┐
              │  tron_sim_controller     │
              │                          │
              │  输入: TronArmCmd        │
              │       + JointState       │
              │  IK: scipy least_squares │
              │       + multi-seed fallback│
              │                          │
              │  发布:                    │
              │  /joint_states            │──▶ robot_state_publisher
              │  /tron/target_markers     │──▶ RViz
              │  /tron/ee_markers         │──▶ RViz
              └──────────────────────────┘
                            │
              ┌─────────────┴─────────────┐
              │ robot_state_publisher     │
              │ 输入: /joint_states       │
              │       + tron2_sim.urdf    │
              │ 输出: TF tree             │
              └───────────────────────────┘
                            │
                            ▼
              ┌──────────────────────────┐
              │  RViz2 (tron_sim.rviz)   │
              │  Fixed Frame: world      │
              │  显示:                   │
              │  ├─ RobotModel           │
              │  ├─ TargetMarkers        │
              │  ├─ EEMarkers            │
              │  ├─ TF display           │
              │  └─ Grid (world)         │
              └──────────────────────────┘
```

---

## 三、URDF 模型 (`tron_description`)

### 3.1 关节链

```
world ──▶ base_link ──▶ base_Link ──▶ base 组件 + 相机 (固定)
                                     │
                    ┌────────────────┴────────────────┐
                    ▼                                 ▼
              左臂 7-DOF                         右臂 7-DOF
              proximal_pitch_L                   proximal_pitch_R
              proximal_roll_L                    proximal_roll_R
              proximal_yaw_L                     proximal_yaw_R
              elbow_L                            elbow_R
              wrist_yaw_L                        wrist_yaw_R
              wrist_pitch_L                      wrist_pitch_R
              wrist_roll_L                       wrist_roll_R
                    │                                 │
                    ▼                                 ▼
              grasper_base_L_Link              grasper_base_R_Link
```

另外包含 `head_pitch` 和 `head_yaw` 两个头部关节，**共计 16 个旋转关节**。

### 3.2 关键配置

| 配置项 | 值 |
|--------|-----|
| 基座 | Fixed-base（`world` → `base_link` → `base_Link`） |
| 左臂工作空间 | x:[0.25, 0.732], y:[-0.213, 0.9], z:[-0.673, 0.5] |
| 右臂工作空间 | x:[0.25, 0.732], y:[-0.9, 0.213], z:[-0.673, 0.5] |
| 末端连杆 | `grasper_base_L_Link`, `grasper_base_R_Link` |
| 坐标系 | 所有数据在 `base_Link` 下 |
| 网格资产 | `package://tron_description/meshes/` → symlink to `~/models/limx/.../meshes` |

---

## 四、IK 求解器 (`urdf_arm_chain.py`)

### 4.1 方法

- **FK**: 沿关节链正向传播变换矩阵（forward chain traversal）
- **IK**: `scipy.optimize.least_squares` 数值求解，残差为 [position_error(3), rotation_error(3)]
- **鲁棒性**: `ik_robust()` 提供多种子回退：3 次不同初始值 → 全部失败则仅位置 IK → 全部失败则返回 None

### 4.2 关键数据结构

```python
@dataclass
class JointSpec:
    name: str
    axis: str       # x / y / z
    origin: np.ndarray  # 4x4 变换矩阵
    limit: tuple[float, float]  # (lower, upper) rad
```

---

## 五、控制器 (`tron_sim_controller_node.py`)

### 5.1 模式

| 模式 | `motion_enabled` | 行为 |
|------|------------------|------|
| `goto` | true | 根据 arm_cmd 目标位姿计算 IK → 按 duration 做 cosine ease 插值 |
| `track` | true | 实时追踪目标位姿 |
| `stop` | true | 保持当前关节角（不运动） |
| N/A | false | 停止发布 /joint_states（冻结机器人） |

### 5.2 安全措施

| 机制 | 说明 |
|------|------|
| `sim_only=True` | 控制器仅限仿真模式，拒绝非仿真调用 |
| 工作空间检查 | IK 前验证目标位姿在 `joint_names.yaml` 定义的范围内 |
| 关节步长限制 | `max_joint_step_rad=0.12 rad`（约 7°），防止突变 |
| cosine ease | goto 模式下使用 `(1-cos(t*PI))/2` 缓入缓出 |

### 5.3 参数

| 参数 | 默认值 | 说明 |
|------|--------|------|
| `sim_only` | `true` | 仅仿真（安全闸） |
| `motion_enabled` | `true` | 运动开关 |
| `max_joint_step_rad` | `0.12` | 每步最大关节变化量 |
| `publish_rate_hz` | `30.0` | 关节状态发布频率 |

---

## 六、真机桥接 (`tron_mirror_real_tcp.py`)

### 6.1 模式

| 模式 | 说明 |
|------|------|
| `joints` | 通过 WebSocket 获取真机关节角 → 发布 `/tron/joint_mirror` (JointState)，**最精确** |
| `tcp` | 获取 SDK `get_move_pose` → 通过 IK 近似 → 发布 `/tron/arm_cmd` (近似) |
| `print-only` | 仅打印关节角和 TCP 位姿，不发布 ROS 消息 |

### 6.2 WebSocket 连接

通过 `tron_ws_joints.py` 模块连接真机 WebSocket，发送 JSON-RPC 请求：
- `request_get_joint_state` — 获取 16 个关节角度
- `request_get_move_pose` — 获取 SDK 计算的末端位姿

**安全：只读，不发送运动指令到真机。**

---

## 七、CLI 工具

### `tron_send_arm_cmd`

向仿真发送 TronArmCmd 指令：

```bash
# 预设位姿
ros2 run tron_sim_pkg tron_send_arm_cmd --preset home --duration 3

# 指定坐标
ros2 run tron_sim_pkg tron_send_arm_cmd --left-x 0.5 --left-y 0.0 --left-z 0.3 --duration 2
```

预设位姿定义在 `config/tron_sim.yaml`：`home`, `reach`, `low`。

### `tron_compare_tcp_pose`

诊断工具：对比 FK 计算与 SDK 返回的 TCP 位姿精度：

```bash
ros2 run tron_sim_pkg tron_compare_tcp_pose --loop
```

输出：位置偏差 (mm)、角度偏差 (deg)、grasper 系方向误差。

---

## 八、启动流程

```
tron_rviz_sim.launch.py
    │
    ├─ [t=0]     tron_sim_controller     (发布 /joint_states)
    ├─ [t=0.3s]  robot_state_publisher   (消费 /joint_states → TF)
    ├─           robot_description_server (发布 /robot_description)
    ├─ (可选)    joint_state_publisher_gui
    └─ (可选)    RViz2 + tron_sim.rviz
```

控制器先于 RSP 启动 300ms，以确保 RSP 订阅 `/joint_states` 时已有数据，减少启动期 TF 告警。

---

## 九、关键文件

| 文件 | 行数 | 用途 |
|------|------|------|
| `tron_description/urdf/tron2_sim.urdf` | 580 | 完整机器人 URDF |
| `tron_description/config/joint_names.yaml` | ~50 | 关节名、工作空间 |
| `tron_sim_pkg/urdf_arm_chain.py` | 268 | FK/IK 运动学库 |
| `tron_sim_pkg/tron_sim_controller_node.py` | 354 | 仿真控制器 |
| `tron_sim_pkg/tron_mirror_real_tcp.py` | ~150 | 真机桥接 |
| `tron_sim_pkg/tron_ws_joints.py` | ~130 | WebSocket 客户端 |

---

## 十、编译注意事项

**编译 `tron_description` 前必须创建 meshes 软链：**

```bash
ln -sfn ~/models/limx/robot-description/tron2/DACH_TRON2A/meshes \
  ~/eagle/ros_ws/src/tron_description/meshes
```

CMakeLists.txt 在构建时检查该软链存在。若缺失，colcon build 会失败。
