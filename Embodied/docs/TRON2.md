# TRON2 双臂集成指南

逐际动力 **TRON2 EDU 双臂 + 二指夹爪** 与本仓库 Kinect 感知管线的对接说明。  
问答与踩坑记录见 **[TRON2_LOG.md](TRON2_LOG.md)**。

官方文档：

- [TRON 2 用户手册](https://limxdynamics.com/zh/documents/844648486841487360)
- [TRON 2 SDK 开发指南](https://limxdynamics.com/zh/documents/847884267345285120)

---

## 1. 本机机器人信息

| 项 | 值 |
|----|-----|
| 序列号 (accid) | `DACH_TRON2A_130` |
| WiFi 热点 | `TRON2A_130_2.4G`，密码 `12345678` |
| 机器人 IP | `10.192.1.2` |
| 开发拓展模块 SSH | `guest@10.192.1.4`（密码见官方手册） |
| 管理页 | http://10.192.1.2:8080 |
| WebSocket 上层接口 | `ws://10.192.1.2:5000` |
| 环境变量 | `ROBOT_TYPE=DACH_TRON2A`（已写入 `~/.bashrc`） |

连接热点后本机一般为 `10.192.1.x`，可 `ping 10.192.1.2` 验证。

---

## 2. 目录与资源分工

```
~/eagle/Embodied/
├── tool/                    # TRON2 只读工具脚本（本仓库）
│   ├── read_joints.sh
│   ├── read_gripper.sh
│   ├── test_gripper.sh
│   ├── mirror_real_to_sim.sh   # 真机姿态 → RViz 仿真镜像
│   ├── tron_handeye_bringup.sh
│   ├── tron_handeye_calibrate.sh
│   ├── tron_handeye_apply_tf.sh
│   ├── tron_read_joint_state_ws.py
│   ├── tron_read_joint_state.py
│   ├── tron_read_gripper_state_ws.py
│   └── tron_read_gripper_state.py
├── document/
│   ├── TRON2.md             # 本文
│   └── TRON2_LOG.md         # 问答与问题解决日志
└── requirements-tron2.txt   # 可选 Python 依赖

~/models/limx/               # 官方 SDK / URDF（不纳入 git 亦可）
├── limxsdk-lowlevel/        # git clone 官方底层 SDK 源码
└── robot-description/       # git clone 官方 URDF
```

脚本在 **Embodied/tool/**；SDK 轮子与 URDF 仍建议放在 **`~/models/limx/`**，与 LocateAnything、YOLO 权重同级。

---

## 3. 环境

```bash
conda activate locateanything
pip install websocket-client    # WebSocket 只读脚本 / tron_handeye TCP
# 若重装 limxsdk：
pip install ~/models/limx/limxsdk-lowlevel/python3/amd64/limxsdk-4.0.2-py3-none-any.whl
```

---

## 4. 两套控制接口（无 limxsdk-highlevel）

| 层级 | 是什么 | 典型用途 |
|------|--------|----------|
| **底层** | `limxsdk-lowlevel`（pip 包名 `limxsdk`） | `subscribeRobotState`、`publishRobotCmd`、自研运控 |
| **上层** | 机器人固件 **WebSocket :5000** + JSON | `request_movep`、`request_get_joint_state`、二指夹爪 |

**没有**名为 `limxsdk-highlevel` 的独立安装包；上层协议在 SDK 文档第 3 章，二指夹爪在第 4.4 节。

---

## 5. 只读测试（安全，不发运动指令）

工作目录：`~/eagle/Embodied`

```bash
conda activate locateanything

# 关节角（推荐 WebSocket）
bash scripts/robot/read_joints.sh

# 二指夹爪状态
bash scripts/robot/read_gripper.sh
```

夹爪**控制测试**（会真实运动，需 `--yes` 或交互确认）：

```bash
bash scripts/robot/test_gripper.sh --action open --yes
bash scripts/robot/test_gripper.sh --action close --yes
bash scripts/robot/test_gripper.sh --action cycle --cycles 2 --hold 2 --yes
```

底层 SDK 方式（备选）：

```bash
bash scripts/robot/read_joints.sh sdk
bash scripts/robot/read_gripper.sh sdk
```

**切勿直接运行**官方示例 `example_tron2.py`、`example_tron2_gripper.py`（内含 `publishRobotCmd` / 夹爪动作循环）。

### 真机姿态 → RViz 仿真镜像

连接机器人热点后，可将真机当前关节/TCP 同步到 RViz（**只读，不发运动指令**）。需先编译 `ros_ws` 并启动仿真 launch，详见 **[TRON_SIM.md](TRON_SIM.md)** §3。

```bash
cd ~/eagle/Embodied

# 仅打印关节角与 TCP（无需 RViz）
bash scripts/robot/mirror_real_to_sim.sh --print-only

# 精确镜像到 RViz（推荐）
bash scripts/robot/mirror_real_to_sim.sh --mode joints
```

---

## 6. 二指夹爪

无需单独 SDK。只读 / 控制接口：

| 操作 | 上层 WebSocket | 底层 SDK |
|------|----------------|----------|
| 读状态 | `request_get_limx_2fclaw_state` | `subscribeGripperState` |
| 控制（勿在调试阶段使用） | `request_set_limx_2fclaw_cmd` | `publishGripperCmd` |

字段：`left/right_opening` 0–100（0=闭合，100=最大张开），`speed`，`force`。

---

## 7. URDF 与 base_link

路径：

```text
~/models/limx/robot-description/tron2/DACH_TRON2A/urdf/robot_grasper.urdf
```

| 注意点 | 说明 |
|--------|------|
| 根 link 名称 | **`base_Link`**（大写 L），不是 ROS 惯用的 `base_link` |
| 双臂关节 | 左 7 + 右 7，索引见 `TRON2_LOG.md` |
| 夹爪末端 | `grasper_base_L/R_Link`（`robot_grasper.urdf`） |
| 对接 ROS | 可加静态 TF：`base_link` → `base_Link` |

---

## 8. 与 Eagle / Magpie 的关系

| 模块 | 角色 |
|------|------|
| `run/detect_kinect_live_yolo_3d.py` | Kinect 感知 + 3D 位姿（只看） |
| Magpie `global_planner` + `kalman_predictor` | 传送带抓取状态机（参考，未接 TRON） |
| **待建** `tron_control` 节点 | WebSocket `request_movep` / 夹爪，订阅感知结果 |

当前阶段：**感知在 Eagle，机器人在 TRON**；手眼标定与 TRON 控制节点尚未实现。

---

## 9. 相关文档

| 文档 | 内容 |
|------|------|
| [TRON_HANDEYE.md](TRON_HANDEYE.md) | **Kinect ↔ base_Link 眼在手外标定**（ArUco + 只读 TCP） |
| [TRON_SIM.md](TRON_SIM.md) | **RViz 双臂仿真**（/tron/arm_cmd + IK） |
| [TRON2_LOG.md](TRON2_LOG.md) | 问答、踩坑、实测结果 |
| [SCRIPTS.md](SCRIPTS.md) | 全仓库脚本索引（含 Kinect） |
| [ARCHITECTURE.md](ARCHITECTURE.md) | Kinect 感知架构 |
