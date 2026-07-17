# TRON2 问答与问题解决日志

记录本项目中与逐际 TRON2（`DACH_TRON2A_130`）相关的疑问、结论与实测。  
总览与操作步骤见 **[TRON2.md](TRON2.md)**。

---

## 2026-07-08 连接与方案可行性

### Q：电脑是否连上机器人？

**结论：已连接。**

| 检查项 | 结果 |
|--------|------|
| WiFi | `TRON2A_130_2.4G` |
| 本机 IP | `10.192.1.129/24` |
| `ping 10.192.1.2` | 通 |
| `http://10.192.1.2:8080` | HTTP 200 |
| WebSocket `:5000` | 端口开放 |
| accid | `DACH_TRON2A_130`（WebSocket `notify_robot_info` 确认） |

**安全**：全程仅 ping / HTTP GET / 只读 WebSocket 查询，未发运动指令。

### Q：双臂 + 传送带抓取是否可行？

**结论：可行，但需新建 TRON 执行层。**

- **可复用**：Eagle Kinect YOLO 3D 感知、Magpie 式 Kalman 前馈、`global_planner` 状态机思路  
- **需新建**：TRON WebSocket 控制节点、双臂任务分配、Kinect↔`base_Link` 手眼标定  
- **Magpie 现状**：仅 UR5 单臂，无 TRON / LimX 代码

---

## 2026-07-08 SDK 下载与关节角读取

### Q：为什么下载的是 `limxsdk-lowlevel`？有没有 `limxsdk-highlevel`？

**结论：没有单独的 highlevel 包。**

| 名称 | 实际含义 |
|------|----------|
| `limxsdk-lowlevel` | 官方唯一 pip/C++ 开发库（仓库名），内含底层 API **和** `publishJsonMessage` 桥接上层 |
| 上层接口 | 机器人固件 **WebSocket `ws://10.192.1.2:5000`**，文档第 3 章（MoveP、关节查询等） |
| 二指夹爪 | 上层 `request_get/set_limx_2fclaw_*`，或底层 `subscribeGripperState` |

机器人「切换模式」指机内 **底层直通 vs 内置运控**，不是再下一个 SDK。

### Q：SDK 装在哪？`python` 找不到？

**结论：必须 `conda activate locateanything`。**

- 轮子路径：`~/models/limx/limxsdk-lowlevel/python3/amd64/limxsdk-4.0.2-py3-none-any.whl`  
- 系统 `python3` 无 `limxsdk`  
- `ROBOT_TYPE=DACH_TRON2A` 已写入 `~/.bashrc`

### Q：在 `scripts/` 目录下运行报错 `scripts/scripts/...`？

**原因**：当前目录已是 `scripts/`，不应再加 `scripts/` 前缀。

**正确**：

```bash
cd ~/eagle/Embodied
bash scripts/robot/read_joints.sh
```

（脚本已从 `~/models/limx/scripts` 迁至 `Embodied/tool/`。）

### 实测：只读关节角（WebSocket）

```
accid=DACH_TRON2A_130
16 个关节 q (rad)，dq≈0（静止）
result=success
```

关节顺序：左臂 7 + 右臂 7 + 头部 2（`head_pitch`、`head_yaw`）。

### 实测：底层 SDK

- `subscribeRobotState` 可读到相同 16 维 `q`  
- 进程退出时 SDK 偶发 segfault → 脚本用 `os._exit(0)` 规避

---

## 2026-07-08 二指夹爪

### Q：二指版要不要单独 SDK？

**结论：不要。** 已包含在 `limxsdk` + WebSocket 协议 4.4 节。

### 只读实测（WebSocket）

```
left   opening=0  speed=0  force=0
right  opening=0  speed=0  force=0
result=success
```

当时双臂夹爪处于闭合状态。

### 将来控制（勿在调试阶段运行）

| 上层 | `request_set_limx_2fclaw_cmd` |
| 底层 | `publishGripperCmd`（见 `example_tron2_gripper.py`，含动作） |

---

## 2026-07-08 URDF 与 base_link

### Q：根坐标系叫什么？

**结论：`base_Link`（不是 `base_link`）。**

- 官方仓库：`github.com/limx-tron2/robot-description`  
- 本机路径：`~/models/limx/robot-description/tron2/DACH_TRON2A/urdf/`  
- 二指版推荐：`robot_grasper.urdf`  
- moveP 参考系：基座下平面中心（与 `base_Link` 一致）

---

## 脚本迁移记录

| 原路径 | 新路径 |
|--------|--------|
| `~/models/limx/scripts/*.py` | `~/eagle/Embodied/tool/tron_read_*.py` |
| `~/models/limx/scripts/read_*.sh` | `~/eagle/Embodied/tool/read_*.sh` |

`~/models/limx/` 仅保留官方 **SDK 源码** 与 **URDF**，不再放业务脚本。

---

## 2026-07-08 RViz 双臂仿真

新增 ROS2 包（`ros_ws/src/`）：

| 包 | 作用 |
|----|------|
| `tron_interfaces` | `TronArmCmd.msg` |
| `tron_description` | `tron2_sim.urdf`，末端 `grasper_base_*` |
| `tron_sim_pkg` | IK 控制器 + RViz launch + `tron_mirror_real_tcp` |

```bash
source ~/eagle/ros_ws/setup_eagle_ros.sh
ros2 launch tron_sim_pkg tron_rviz_sim.launch.py
ros2 run tron_sim_pkg tron_send_arm_cmd --preset low --duration 2

# 真机镜像见 Embodied/tool/mirror_real_to_sim.sh（TRON_SIM.md §3）
```

文档：`TRON_SIM.md`。全程 `sim_only`，不发 WebSocket。

### RViz 坐标系叠在一起

**原因**：`tron2_sim.urdf` 曾有两个根 link（`world` 与 `base_link` 同时挂 `base_Link`），`check_urdf` 报错，TF 树无效。

**修复**：改为单链 `world → base_link → base_Link → …`，已更新 URDF 与 `tron_sim.rviz`。

```bash
# 重新安装 URDF 后重启 launch
colcon build --packages-select tron_description tron_sim_pkg --symlink-install
source ~/eagle/ros_ws/setup_eagle_ros.sh
ros2 launch tron_sim_pkg tron_rviz_sim.launch.py
```

RViz：**Fixed Frame = `world`**；TF 只显示 `base_Link` 与两个 `grasper_base_*`。

**`tron_sim_controller` 崩溃 / 大量 No transform`**：若 launch 日志出现 `ParameterNotDeclaredException: arm_cmd_topic`，说明控制器未启动，没有 `/joint_states`，所有关节 TF 会缺失。更新 `tron_sim_pkg` 后重启 launch；终端应看到 `TRON2 sim controller started`。

---

新增 `tool/tron_test_gripper_ws.py` + `tool/test_gripper.sh`，通过上层 WebSocket `request_set_limx_2fclaw_cmd` 控制开合。

| 参数 | 范围 | 说明 |
|------|------|------|
| `left/right_opening` | 0–100 | 0=闭合，100=最大张开 |
| `left/right_speed` | 0–100 | 越大越快 |
| `left/right_force` | 0–100 | 夹持力 |

安全：默认需输入 `yes` 确认，或传 `--yes`；`--dry-run` 只打印 JSON。

```bash
bash scripts/robot/test_gripper.sh --action cycle --cycles 2 --hold 2 --yes
```

---

## 2026-07-08 真机 → 仿真镜像

新增 `tool/mirror_real_to_sim.sh` + `tron_sim_pkg/tron_mirror_real_tcp.py`：WebSocket 只读关节 → URDF FK → 驱动 RViz。

| 模式 | 说明 |
|------|------|
| `--print-only` | 打印 16 关节角 + 左右 `grasper_base_*` TCP（`base_Link` 系） |
| `--mode joints` | 发布 `/tron/joint_mirror`，仿真侧 1:1 关节镜像（**推荐**） |
| `--mode tcp` | FK 后发 `/tron/arm_cmd`，经 IK 可能有偏差 |

```bash
cd ~/eagle/Embodied
bash scripts/robot/mirror_real_to_sim.sh --print-only
bash scripts/robot/mirror_real_to_sim.sh --mode joints   # 需另开终端 launch RViz
```

### `AMENT_TRACE_SETUP_FILES: 未绑定的变量`

**现象**：`bash scripts/robot/mirror_real_to_sim.sh` 在 `source setup_eagle_ros.sh` 时报错。

**原因**：脚本若使用 `set -u`，ROS `setup.bash` 会访问未定义的 `AMENT_TRACE_SETUP_FILES`。

**修复**：`mirror_real_to_sim.sh` 改为 `set -eo pipefail`，`source` ROS 前临时 `set +u`。

### `ModuleNotFoundError: No module named 'websocket'`

**现象**：`ros2 run tron_sim_pkg tron_mirror_real_tcp` 失败。

**原因**：`ros2 run` 使用系统 Python（无 `websocket-client`），而 WebSocket 读关节在 conda `locateanything` 环境。

**修复**：脚本改为 `python -m tron_sim_pkg.tron_mirror_real_tcp`（`conda activate` + `source setup_eagle_ros.sh` 后，同一 Python 同时具备 `websocket` 与 `rclpy`）。

### tcp 模式 RViz 不更新

**现象**：`--mode joints` 有效，`--mode tcp` 日志显示已发布 `/tron/arm_cmd`，但 RViz 不动（或几乎不动）。

**原因**：
1. 控制器 `max_joint_step_rad=0.12`，IK 解算后每步最多动 0.12 rad；肘关节常需 0.5–0.9 rad，单条消息只动一小截。
2. 发布后立即 `shutdown`，DDS 偶发丢消息。

**修复**：
- `TronArmCmd` 新增 `max_joint_step`（`-1`=不限步长）；镜像 tcp 模式发 `-1`。
- `tron_mirror_real_tcp` 发布后 `spin_once` 并等待 `duration` 再退出。

### 第二次 tcp 镜像 RViz 不更新

**现象**：第一次 tcp 有效，调整真机后再发，launch 无 `IK ok` 日志，RViz 不动。

**原因**：每次脚本新建临时 Publisher，若 DDS 尚未匹配 `tron_sim_controller` 订阅者就 `publish`，消息会丢（第二次更容易复现）。

**修复**：发布前 `get_subscription_count() > 0` 等待最多 3s；连发 3 次；控制器增加 `收到 arm_cmd` / `IK 失败` 日志。

### 头部关节顺序修正

`joint_names.yaml` 中 `head_pitch_Joint`（索引 14）在 `head_yaw_Joint`（索引 15）之前，与真机 WebSocket 返回顺序一致。

---

## 2026-07-09 Kinect ↔ base_Link 手眼标定

新增 `tron_handeye_pkg` + `Embodied/tool/tron_handeye_bringup.sh`：

- TRON2 无 RTDE 式 TCP 流 → `tron_tcp_pose_publisher` 只读关节 + FK → `/end_pose`（`base_Link`）
- 标定复用 `~/handeye_calibration` 的 Kinect/ArUco/`handeye_calibration_node`
- 相机帧沿用 `rgb_camera_link`，不在 Eagle 侧重复 optical 转换
- **标定结果目录**：`Embodied/calib_data/`（脚本 `tron_handeye_calibrate.sh` / `tron_handeye_apply_tf.sh`）
- 文档：`TRON_HANDEYE.md`

---

## 待办（未做）

- [ ] Kinect ↔ TRON `base_Link` 手眼标定  
- [ ] ROS2 `tron_control_pkg`（WebSocket 上层，对接 Magpie 式 `/arm_cmd`）  
- [ ] 双臂任务分配与碰撞约束  
- [ ] 真机 MoveP / 夹爪控制（需明确安全流程后再做）
