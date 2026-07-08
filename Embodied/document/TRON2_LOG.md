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
bash tool/read_joints.sh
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

## 2026-07-08 夹爪控制测试脚本

新增 `tool/tron_test_gripper_ws.py` + `tool/test_gripper.sh`，通过上层 WebSocket `request_set_limx_2fclaw_cmd` 控制开合。

| 参数 | 范围 | 说明 |
|------|------|------|
| `left/right_opening` | 0–100 | 0=闭合，100=最大张开 |
| `left/right_speed` | 0–100 | 越大越快 |
| `left/right_force` | 0–100 | 夹持力 |

安全：默认需输入 `yes` 确认，或传 `--yes`；`--dry-run` 只打印 JSON。

```bash
bash tool/test_gripper.sh --action cycle --cycles 2 --hold 2 --yes
```

---

## 待办（未做）

- [ ] Kinect ↔ TRON `base_Link` 手眼标定  
- [ ] ROS2 `tron_control_pkg`（WebSocket 上层，对接 Magpie 式 `/arm_cmd`）  
- [ ] 双臂任务分配与碰撞约束  
- [ ] 真机 MoveP / 夹爪控制（需明确安全流程后再做）
