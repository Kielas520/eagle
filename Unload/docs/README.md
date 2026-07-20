# Unload 文档索引

## 入口文档

| 文件 | 内容 |
|------|------|
| [../README.md](../README.md) | 项目总览 + 指令速查 |
| [DEV.md](DEV.md) | 开发指南（安全 / 仿真 / 架构） |
| [FEASIBILITY.md](FEASIBILITY.md) | 可行性分析 |
| [TODO.md](TODO.md) | 待办与实施顺序 |

## 模块说明

### src/robot/ — 机器人控制包（臂 + 手）

| 层 | 路径 | 说明 |
|----|------|------|
| interface | `src/robot/interface/` | `ArmController`, `HandController` Protocol |
| core | `src/robot/core/arm.py` | `G1Arm` movej / movep（dry_run / sim / real） |
| core | `src/robot/core/hand.py` | `Dex3Hand` 开合原语 |
| core | `src/robot/core/joints.py` | G1_23 关节索引 |
| core | `src/robot/core/viz.py` | MuJoCo 运动学可视化 |
| core | `src/robot/core/dds.py` | CycloneDDS 初始化 |
| core | `src/robot/core/log.py` | 日志 |
| config | `src/robot/config/` | 默认位姿 / 工作空间参数 |
| test | `src/robot/test/mock.py` | MockArm, MockHand（离线测试） |

### src/ik/ — 逆运动学独立模块

| 层 | 路径 | 说明 |
|----|------|------|
| interface | `src/ik/interface/` | `IKSolver` Protocol |
| core | `src/ik/core/g1_ik.py` | `G1ArmIK` Pinocchio + CasADi |
| config | `src/ik/config/` | URDF 路径配置 |
| test | `src/ik/test/mock.py` | `MockIK` |

### app/ — 入口（只组装）

| 脚本 | 说明 |
|------|------|
| `app/smoke_arm_hand.py` | 臂 + 手最小闭环 smoke |
| `app/sim_ik_smoke.py` | IK/MoveP 纯仿真 smoke |

### tools/ — 工具与参数

#### tools/setup/ — SDK 环境

| 命令 | 干什么 | 动真机？ |
|------|--------|----------|
| `setup_sdk.sh` | 安装 CycloneDDS、挂 SDK | 否 |
| `verify_sdk.sh` | 检查 import | 否 |
| `cyclonedds.xml` | DDS 网卡模板 | — |

#### tools/teach/ — 示教 & 联调

| 命令 | 干什么 | 动真机？ |
|------|--------|----------|
| `teach_passive.sh` / `teach_passive.py` | 臂被动示教：持续 `kp=kd=0`，可手拖定位 | 发 lowcmd 被动 |
| `read_joints.sh` / `read_joints.py` | 只读臂+Dex3 关节；`--teach` / `--save` 写入原子动作 JSON | 否 |
| `check_g1_connection.sh` | 只读 `rt/lowstate` 心跳 | 否 |
| `unload_poses.json` | 示教点库（home / via / pick / place …） | — |
| `poses_home.json` | smoke 用的简易 home | — |

## 架构

```
app/smoke_arm_hand.py         ← 薄入口：组装 + CLI
    │
    ├── src/robot/interface/  ← ArmController, HandController Protocol
    ├── src/robot/core/       ← G1Arm, Dex3Hand
    ├── src/robot/test/mock   ← MockArm, MockHand
    ├── src/ik/interface/     ← IKSolver Protocol
    ├── src/ik/core/          ← G1ArmIK
    └── src/ik/test/mock      ← MockIK

依赖方向：app → interface ← core/mock
         app 负责接线，core 不知道 app 存在
```
