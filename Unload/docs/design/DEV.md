# Unload 开发指南（G1D + Dex3）

> 原则：**安全第一** → **先仿真/干跑** → **再上真机 `--yes`**。  
> 参考：[LeRobot Unitree G1](https://huggingface.co/docs/lerobot/en/unitree_g1)（Pinocchio + CasADi IK → SDK 关节）；仿真节奏对齐 [TRON2 RViz 仿真](../Embodied/document/TRON_SIM.md)。

---

## 1. 与 TRON2 上料的对照

| 项 | TRON2 `Embodied/` | G1D `Unload/` |
|----|-------------------|---------------|
| 笛卡尔接口 | WebSocket `MoveJ` / `MoveP` | **无官方 MoveP**；需 Pinocchio IK + 关节 PD |
| 仿真 | RViz + URDF + scipy IK，`sim_only=true` | **MuJoCo**（LeRobot EnvHub）或 Phase 2 自建 RViz |
| 末端 | 二指爪 `opening%` | Dex3 7DoF，`open/grasp/release` 原语 |
| 控制通道 | WebSocket | DDS `rt/lowcmd`（臂）+ `rt/dex3/*`（手） |
| 臂 DoF | 10DoF（5/侧） | **14DoF（7/侧）** — 腕部 pitch/yaw 可用 |
| 默认模式 | dry-run → `--yes` | **相同** |

**禁止**：在 Unload 里 `import Embodied.lib.grasp_execute` 或复用 TRON WebSocket。

---

## 2. 安全协议（最高优先级）

### 2.1 开发阶段门禁

1. **默认 dry-run**：所有 `app/*.py` 必须 `--yes` 才发 DDS 指令（与上料一致）。
2. **仿真优先**：Phase 0–1 在 MuJoCo 或纯 IK 可视化验证轨迹，再接网卡。
3. **单进程独占**：同一时刻只允许一个进程持有 `rt/lowcmd` / `rt/lowcmd`。启动前执行 `tools/teach/check_g1_connection.sh`（待 Phase 1）。
4. **人机在场**：真机调试必须有人在急停旁；禁止远程 unattended 跑 `--yes`。
5. **工作空间盒**：在 `tools/unload_params.json` 配置 base 系 XYZ 粗盒；超界直接 abort，不送 IK。
6. **关节软限位**：发送前 clamp 到 G1D 臂关节限位（参考 `G1D_ArmController`）。
7. **Ctrl+C**：捕获后优先发阻尼/停控（对齐 xr_teleoperate 的 go_home 或 disable arm_sdk）。
8. **DDS 网卡**：`ChannelFactoryInitialize(0, "enx...")` 必须指向 **G1 专用网口**，勿与上料机/办公网混用。

### 2.2 真机 checklist（每次上电）

- [ ] 周围无人员/障碍物，Dex3 指尖无缠绕
- [ ] 确认无其他进程占用 DDS（录放、teleop、LeRobot）
- [ ] `source Unload/env.sh` 后 `python -c "import unitree_sdk2py"` 成功
- [ ] 先 `--dry-run` / `sim_only` 跑一遍完整轨迹
- [ ] 低幅度 smoke：`home → 小位移 → home`，再 `--yes`

---

## 3. MoveJ / MoveP 设计（对齐 LeRobot，非 TRON WS）

官方 G1 **没有** TRON 式笛卡尔 MoveP。Unload 自建两层原语（**已实现**）：

### 3.1 MoveJ（关节空间）— `src/robot/core/arm.py`

```
目标关节 q*  →  时间参数化插值 q(t)  →  rt/lowcmd motor_cmd (kp/kd/q)
```

```python
from src.robot.core import G1Arm
arm = G1Arm(mode="sim")          # dry_run | sim | real
arm.movej(q10, duration_s=2.0)   # 双臂 10DoF 或配合 arm="left"|"right"
arm.go_home()
```

### 3.2 MoveP（笛卡尔）— IK + MoveJ

```
目标 TCP (pos + quat)  →  Pinocchio+CasADi IK  →  q*  →  MoveJ 插值  →  arm_sdk
```

```python
arm.movep(right_xyz=[0.36, -0.15, 0.10], duration_s=2.0)
# 或 arm.movep(left_T=T4x4, right_T=T4x4)
```

实现：`src/ik/core/g1_ik.py`（G1D，URDF 来自 xr_teleoperate assets）。  
需 `conda activate lerobot`（pinocchio + casadi）。

### 3.3 仿真 / 入口命令（每条干什么）

| 命令 | 干什么 | 动真机？ |
|------|--------|----------|
| `python app/sim_ik_smoke.py --viz` | IK + MoveP，**MuJoCo 窗口**看臂（≈ TRON RViz） | 否 |
| `python app/smoke_arm_hand.py --sim --viz` | 完整 smoke + MuJoCo | 否 |
| `python app/sim_ik_smoke.py` | 同上但无窗口（只日志） | 否 |
| `bash tools/teach/check_g1_connection.sh <网卡>` | 只读 lowstate 心跳 | 否 |
| `python app/smoke_arm_hand.py --yes --iface <网卡>` | 真机 smoke | **是** |

模型：`xr_teleoperate/assets/g1/g1_body29_hand14.xml`；仅运动学刷新，腿/腰锁定。详见 [docs/README.md](README.md)。

```bash
conda activate lerobot && source ~/eagle/Unload/env.sh
python app/sim_ik_smoke.py --viz
python app/smoke_arm_hand.py --sim --viz
```

### 3.4 与 Dex3 的配合

- 臂：`rt/lowcmd`（`G1Arm` real 模式）
- 手：`Dex3Hand` → `rt/dex3/*/cmd`
- 抓取序列：`open → movep(approach) → grasp_box → movej(via) → movej(place) → release`

参考实现（按优先级）：

| 来源 | 路径 | 说明 |
|------|------|------|
| Unload（本仓） | `src/ik/core/g1_ik.py` / `src/robot/core/arm.py` | **优先使用** |
| LeRobot | `g1_kinematics.py` → `G1_29_ArmIK` | 文档参考；G1D 用 23 |
| xr_teleoperate | `robot_arm_ik.py` | URDF / 算法同源 |

---

## 4. 仿真路径（先 sim，后 real）

### 4.1 方案 A — MuJoCo（推荐，与 LeRobot 一致）

LeRobot 文档：`--robot.is_simulation=true` 加载 HuggingFace EnvHub `lerobot/unitree-g1-mujoco`。

```bash
source ~/eagle/Unload/env.sh
# 需 conda pinocchio + pip lerobot[unitree_g1] + mujoco（见 tools/setup/setup_sdk.sh）

lerobot-teleoperate \
  --robot.type=unitree_g1 \
  --robot.is_simulation=true \
  --teleop.type=unitree_g1 \
  --teleop.id=wbc_unitree \
  --display_data=true
```

**用途**：验证整机动力学、loco+臂联动、相机 ZMQ 链路。  
**局限**：与下料脚本 `Unload/src/` 尚未直连；Phase 1 后可写 `app/sim_ik_smoke.py` 只测 IK+MuJoCo 关节。

### 4.2 方案 B — RViz 镜像（对齐 TRON2，后期可选）

TRON2 模式：`arm_cmd → IK → /joint_states → RViz`，`sim_only=true` 不发真机。

G1 可复刻：

```
Unload/app/sim_send_tcp.py  →  目标 TCP
    → src/ik/core/g1_ik.py (Pinocchio)
    → /joint_states (或 internal state)
    → robot_state_publisher + RViz
```

需 G1D URDF（Hub 或 xr_teleoperate assets）。**Phase 1 真机 smoke 完成后**再做，避免重复造轮子。

### 4.3 方案 C — MuJoCo 运动学窗口（已实现，对齐 TRON RViz）

```bash
conda activate lerobot && source ~/eagle/Unload/env.sh
python app/sim_ik_smoke.py --viz              # MoveP + MuJoCo
python app/smoke_arm_hand.py --sim --viz      # 完整 smoke + 窗口
```

实现：`src/robot/core/viz.py`（`mj_forward` + `launch_passive`，不 `mj_step`）。  
无显示器时去掉 `--viz`，仅日志。

### 4.4 方案 D — 纯日志 dry-run

```bash
python app/smoke_arm_hand.py                  # 只打印，最快
```

### 4.5 仿真问题清单（已知）

| 问题 | 影响 | 缓解 |
|------|------|------|
| LeRobot sim 默认 G1_29 + loco 控制器 | G1D 23DoF 不一致 | sim 只测 IK/臂；真机用 G1D_ArmIK |
| MuJoCo Hub URDF 与现场 Dex3 外形差 | 碰撞/可视化偏差 | 抓放以真机 TCP 标定为准 |
| `is_simulation=true` 不走真实 DDS | 无法测网卡/延迟 | sim 后必须单独 smoke DDS |
| Pinocchio 必须 conda-forge | pip 版无 CasADi 绑定 | `conda install -c conda-forge "pinocchio>=3,<4"` |
| cyclonedds 版本锁定 0.10.2 | 与系统 DDS 冲突 | 独立 `CYCLONEDDS_HOME`，勿混装 |
| 多进程抢 `rt/lowcmd` | 危险乱力矩 | 启动脚本互斥检查 |

---

## 5. 日志规范

对齐上料 `Embodied/lib/grasp_log.py`：默认精简，`--verbose` 打满。

### 5.1 模块

- 规划：`src/robot/core/log.py`（待建，接口 mirror `grasp_log`）
- 运行日志目录：`Unload/log/YYYYMMDD/`（gitignore）
- 单次运行：`unload_YYYYMMDD_HHMMSS.log` + 终端 tee

### 5.2 级别与字段

| 级别 | 内容 |
|------|------|
| INFO | 阶段切换：`HOME`, `DETECT`, `PLAN`, `MOVEJ`, `MOVEP`, `DEX3`, `DONE` |
| WARN | `IK_FAIL`, `REACH_SKIP`, `TIMEOUT`, `NEAR_LIMIT` |
| ERROR | DDS 断连、超工作空间、急停 |
| DEBUG | 仅 `--verbose`：完整 JSON、每帧 joint、notify |

### 5.3 单行摘要约定

```
[cmd] movep t=1.2s right_xyz=[0.45, -0.12, 0.88] quat_err_deg=3.1
[cmd] movej t=0.8s left_arm home
[cmd] dex3_grasp opening=0.35 force_ok=1
[skip] yaw=38.2° > yaw_max_grasp_deg=30
```

- SDK `notify status=UNKNOW`：默认**不打印**（与上料一致）
- 每段轨迹结束：`[result] ok=1 pos_err_mm=4.2 joint_max_delta=0.08`

### 5.4 记录示例

```bash
mkdir -p ~/eagle/Unload/log
source ~/eagle/Unload/env.sh
python app/smoke_arm_hand.py --verbose 2>&1 | tee ~/eagle/Unload/log/$(date +%Y%m%d)/smoke_$(date +%H%M%S).log
```

---

## 6. 环境与 SDK

### 6.1 一键安装 / 异地复现

| 命令 | 干什么 |
|------|--------|
| `bash tools/setup/setup_sdk.sh` | 克隆/复用 CycloneDDS + unitree_sdk2_python，装 `requirements.txt` |
| `source env.sh` | 注入 `CYCLONEDDS_HOME`、`PYTHONPATH`（每个新终端都要） |
| `bash tools/setup/verify_sdk.sh` | 验证 import，不动机器人 |
| `INSTALL_SIM=1 bash tools/setup/setup_sdk.sh` | 额外装 pinocchio（conda）+ mujoco 等仿真依赖 |

```bash
bash ~/eagle/Unload/tools/setup/setup_sdk.sh
source ~/eagle/Unload/env.sh
bash ~/eagle/Unload/tools/setup/verify_sdk.sh

# 仅 Python 包（CYCLONEDDS_HOME 与 unitree_sdk2_python 已就绪时）
pip install -r ~/eagle/Unload/requirements.txt
```

| 文件 | 用途 |
|------|------|
| [`requirements.txt`](../requirements.txt) | DDS 真机核心（异地最小复现） |
| [`requirements-sim.txt`](../requirements-sim.txt) | MuJoCo 等；**pinocchio 仍须 conda-forge** |

### 6.2 依赖说明

| 组件 | 版本/来源 | 用途 |
|------|-----------|------|
| CycloneDDS | 0.10.x，源码装到 `CYCLONEDDS_HOME` | unitree_sdk2_python |
| cyclonedds (pip) | ==0.10.2（见 requirements.txt） | Python 绑定 |
| unitree_sdk2_python | git + PYTHONPATH / editable | DDS 臂/手/状态 |
| pinocchio | conda-forge >=3,<4 | CasADi IK + RNEA |
| mujoco 等 | requirements-sim.txt | MuJoCo 仿真 smoke |

默认 **复用** `~/data_collection/third_party/` 已克隆/编译的 cyclonedds 与 sdk，避免重复下载。

### 6.3 环境变量（`Unload/env.sh`）

```bash
export UNLOAD_ROOT=~/eagle/Unload
export DATA_COLLECTION_ROOT=~/data_collection
export CYCLONEDDS_HOME=${DATA_COLLECTION_ROOT}/third_party/cyclonedds/install
export CYCLONEDDS_URI="file://${UNLOAD_ROOT}/tools/setup/cyclonedds.xml"  # 按需改网卡
```

### 6.4 双 Python 环境

| 用途 | 环境 | 命令 |
|------|------|------|
| DDS 真机 / smoke | 系统 Python 3.10 | `source env.sh` → cyclonedds + unitree_sdk2py |
| Pinocchio IK / MuJoCo | conda `lerobot` | `conda activate lerobot` 后再 `source env.sh` |

安装记录见 [log/INSTALL.md](../log/INSTALL.md)。

### 6.5 参考代码路径（只读，勿改 third_party）

```
data_collection/third_party/
├── unitree_sdk2_python/          # DDS Python SDK
├── xr_teleoperate/teleop/robot_control/
│   ├── robot_arm.py              # G1D_ArmController, rt/lowcmd
│   └── robot_arm_ik.py           # G1D_ArmIK (Pinocchio+CasADi)
└── unitree_IL_lerobot/.../robot_hand_unitree.py  # Dex3_1_Controller
```

---

## 7. 推荐开发顺序

1. `setup_sdk.sh` + `verify_sdk.sh`  
2. MuJoCo 或 `--dry-run` IK smoke  
3. `src/robot/core/arm.py` + `src/robot/core/hand.py` + `run/smoke_arm_hand.py --yes`（小幅度）  
4. 手眼 + 检测 + 静态闭环（见 [TODO.md](../tracking/TODO.md)）

---

## 8. 相关文档

- FEASIBILITY.md（同目录） — 可行性与风险  
- [TODO.md](../tracking/TODO.md) — Phase 0–6  
- [TRON_SIM.md](../Embodied/document/TRON_SIM.md) — RViz 仿真参考  
- [LeRobot G1 官方文档](https://huggingface.co/docs/lerobot/en/unitree_g1)
