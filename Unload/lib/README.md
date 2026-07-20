# Unload/lib — G1D + Dex3 控制层

| 模块 | 作用 |
|------|------|
| `unload_log.py` | 精简 / verbose 日志 |
| `g1_joints.py` | G1_23 臂关节索引 |
| `g1_mujoco_viz.py` | MuJoCo 运动学可视化（`--viz`） |
| `g1_ik.py` | Pinocchio + CasADi 臂 IK（对齐 LeRobot / xr_teleoperate） |
| `g1_arm.py` | **movej / movep**；模式 `dry_run` / `sim` / `real` |
| `dex3_hand.py` | Dex3 开合原语 |
| `dds_init.py` | CycloneDDS ChannelFactory 初始化 |

用法见 `../run/smoke_arm_hand.py`、`../run/sim_ik_smoke.py`。
