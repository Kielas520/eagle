# Unload（G1D + Dex3 下料）

与 `../Embodied/`（TRON2 上料）**隔离**的工位代码。上料完成路径与参数勿直接改这里；可复用的仅是「流程经验」与部分视觉算法思路。

| | 上料 `Embodied/` | 下料 `Unload/` |
|--|------------------|----------------|
| 机器人 | 逐际 TRON2 | 宇树 G1D 通用版 |
| 控制 | WebSocket MoveJ/MoveP | `unitree_sdk2_python`（DDS）→ 自研 `movej`/`movep` |
| 末端 | 逐际二指爪 | Dex3 |
| 相机 | Azure Kinect | Azure Kinect（计划同部署） |
| 工位 | 传送带前上料 | 传送带下半下料区 |

项目文档：[DEV](docs/design/DEV.md) · [FEASIBILITY](docs/design/FEASIBILITY.md) · [TODO](docs/tracking/TODO.md) · [调试指南](docs/guides/DEBUG.md)

通用方法论文档：[robot_docs/](robot_docs/) · [入门指南](robot_docs/ROBOT_INTRO.md) · [初级运控](robot_docs/CONTROL_BASIC.md) · [高级运控](robot_docs/CONTROL_ADVANCED.md) · [开发方法论](robot_docs/METHODOLOGY.md)

依赖：[`requirements.txt`](requirements.txt)（DDS 核心）· [`requirements-sim.txt`](requirements-sim.txt)（仿真额外）

---

## 指令速查（每条干什么）

按顺序跑。**默认都不发真机指令**；只有带 `--yes` 的才会动真机。

### 1. 装环境 / 验依赖

| 命令 | 干什么 | 什么时候用 | 会不会动机器人 |
|------|--------|------------|----------------|
| `bash tools/setup/setup_sdk.sh` | 装 CycloneDDS、`cyclonedds==0.10.2`，挂好 `unitree_sdk2_python` 路径；可选 `INSTALL_SIM=1` 装 pinocchio/mujoco | **新机器第一次**，或依赖坏了重装 | 否 |
| `source env.sh` | 设置 `CYCLONEDDS_HOME`、`PYTHONPATH`（含 Unload + SDK） | **每次开新终端**跑 Unload 脚本前 | 否 |
| `bash tools/setup/verify_sdk.sh` | 检查能否 `import cyclonedds` / `unitree_sdk2py`，以及 pinocchio 是否可用 | 装完或换机器后确认环境 | 否 |
| `pip install -r requirements.txt` | 只装 pip 包（已有 `CYCLONEDDS_HOME` 和 SDK 源码时） | 异地复现、不想跑完整 setup | 否 |

```bash
bash ~/eagle/Unload/tools/setup/setup_sdk.sh
source ~/eagle/Unload/env.sh
bash ~/eagle/Unload/tools/setup/verify_sdk.sh
```

### 2. 仿真 / dry-run（推荐日常调试）

`movep` / IK 需要 Pinocchio，请先：

```bash
conda activate lerobot
source ~/eagle/Unload/env.sh
```

| 命令 | 干什么 | 什么时候用 | 会不会动机器人 |
|------|--------|------------|----------------|
| `python app/sim_ik_smoke.py` | **只测 IK + MoveP**（无窗口，只打日志） | 调 IK、改工作空间 | **否** |
| `python app/sim_ik_smoke.py --viz` | 同上，并打开 **MuJoCo 窗口**看臂动（对齐 TRON2 的 RViz） | 日常仿真调试，看姿态 | **否** |
| `python app/smoke_arm_hand.py` | **干跑完整流程**：只打印规划 | 看步骤对不对 | **否** |
| `python app/smoke_arm_hand.py --sim --viz` | 内存仿真 + **MuJoCo 可视化**完整 smoke | 验证轨迹与手势 | **否** |
| `python app/smoke_arm_hand.py --sim` | 仿真但不弹窗 | 无 DISPLAY 的机器 | **否** |

```bash
python ~/eagle/Unload/app/sim_ik_smoke.py --viz         # 推荐：MuJoCo 看 MoveP
python ~/eagle/Unload/app/smoke_arm_hand.py --sim --viz # 推荐：完整 smoke + 窗口
python ~/eagle/Unload/app/smoke_arm_hand.py             # 干跑看步骤（无窗口）
```

> 可视化说明：与 TRON2 的 RViz 同类——**只刷新运动学姿态**（`mj_forward`），不跑全身动力学；模型用 `g1_body29_hand14.xml`，G1_23 腕 pitch/yaw 固定为 0。需本机有图形界面（`DISPLAY`）。

### 3. 真机（危险）

| 命令 | 干什么 | 什么时候用 | 会不会动机器人 |
|------|--------|------------|----------------|
| `bash tools/teach/check_g1_connection.sh [网卡]` | **只读**订阅 `rt/lowstate`，确认 DDS 通、有心跳 | 上电后、`--yes` 之前 | **否**（只订阅） |
| `bash tools/teach/read_joints.sh --iface <网卡>` | **只读**臂+Dex3 关节；`--teach`/`--save` 写入原子动作 JSON（对齐 TRON2 示教） | 设计 home/via/place/grasp 点位 | **否** |
| `python app/smoke_arm_hand.py --yes --iface <网卡>` | 向臂+Dex3 **真发**关节指令，跑同一套 smoke | 现场小幅度联调；**急停必须在旁** | **会** |

```bash
# 把 enxXXXX 换成 G1 专用网卡名
bash ~/eagle/Unload/tools/teach/check_g1_connection.sh enxXXXX
bash ~/eagle/Unload/tools/teach/read_joints.sh --iface enxXXXX --teach   # 示教原子动作
python ~/eagle/Unload/app/smoke_arm_hand.py --yes --iface enxXXXX
```

可选：`INSTALL_SIM=1 bash tools/setup/setup_sdk.sh` — 在 conda 里装 pinocchio + mujoco（给 IK/仿真用），不发真机指令。

---

## 示教原子动作（对齐 TRON2）

G1D **开机「调试模式」≠ 可拖动**。默认手臂发沉、会垂回自然下垂；要手掰定位须先开被动：

```bash
# 终端 1：被动示教（急停在旁，输入 yes）
bash tools/teach/teach_passive.sh --iface enxXXXX --yes

# 终端 2：拖到位后保存
bash tools/teach/read_joints.sh --iface enxXXXX --save home
bash tools/teach/read_joints.sh --iface enxXXXX --teach   # 或交互录入多个点
```

也可直接：

```bash
source ~/eagle/Unload/env.sh
bash tools/teach/read_joints.sh --iface enxXXXX --once           # 只看当前（不被动）
bash tools/teach/read_joints.sh --iface enxXXXX --save home
bash tools/teach/read_joints.sh --iface enxXXXX --teach
```

写入 [`tools/teach/unload_poses.json`](tools/teach/unload_poses.json)。关节约定：`arm_q` 10 维（左5+右5），`dex3_*_q` 各 7 维。详见 [`docs/README.md`](docs/README.md)。

---

## 代码接口（给写流程用）

| API | 作用 |
|-----|------|
| `G1Arm.movej(q, …)` | 关节空间运动（示教点 / IK 结果） |
| `G1Arm.movep(right_xyz=…)` | 笛卡尔：Pinocchio IK → movej |
| `G1Arm.go_home()` | 回 home 关节 |
| `Dex3Hand.open()` / `grasp_box()` / `release()` | 手张开 / 捏盒 / 松开 |

模式：`dry_run`（默认）→ `--sim` → `--yes`（real）。详见 [docs/DEV.md](docs/DEV.md)、[docs/README.md](docs/README.md)。
