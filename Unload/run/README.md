# Unload/run — 入口脚本说明

每个脚本**默认不发真机 DDS**。真机必须显式 `--yes`。  
仿真要**看见效果**请加 `--viz`（MuJoCo 窗口，作用类似 TRON2 的 RViz）。

## `sim_ik_smoke.py` — 专测 IK / MoveP

**干什么：**  
home FK → 右臂前伸 → Pinocchio IK → `movej` → 回 home。加 `--viz` 时弹出 MuJoCo，实时看臂摆动。

```bash
conda activate lerobot && source ~/eagle/Unload/env.sh
python run/sim_ik_smoke.py --viz              # 推荐：有窗口
python run/sim_ik_smoke.py --viz --hold 5     # 结束后多看几秒
python run/sim_ik_smoke.py                    # 无窗口，只打日志
```

| 参数 | 干什么 |
|------|--------|
| `--viz` | 打开 MuJoCo 被动查看器 |
| `--hold SEC` | 结束后窗口停留（默认 2） |
| `--delta-x M` | 右臂前伸量（默认 0.05） |
| `--dry-run` | dry_run 模式（可与 `--viz` 同用） |
| `--verbose` | IK 明细 |

---

## `smoke_arm_hand.py` — 臂 + 手最小闭环

**干什么：** home → 开手 → 抬右臂 → 合/松 → 小 movep → home。

```bash
python run/smoke_arm_hand.py --sim --viz   # 推荐：仿真 + MuJoCo
python run/smoke_arm_hand.py --sim         # 仿真无窗口
python run/smoke_arm_hand.py               # 干跑日志
# python run/smoke_arm_hand.py --yes --iface enxXXXX
```

| 参数 | 干什么 |
|------|--------|
| `--sim` | 内存插值仿真，不发 DDS |
| `--viz` | MuJoCo 看姿态（勿与 `--yes` 同用） |
| `--hold` | 结束后窗口停留 |
| `--yes` | 真机发指令 |
| `--no-hand` / `--no-ik` | 跳过手 / 跳过 movep |

---

## 可视化 vs TRON2

| | TRON2 | Unload G1 |
|--|-------|-----------|
| 窗口 | RViz2 + URDF | **MuJoCo** + `g1_body29_hand14.xml` |
| 更新方式 | `/joint_states` → TF | `set_arm_q` → `mj_forward` → `viewer.sync` |
| 是否动力学 | 否（运动学） | 否（运动学，基座锁定站立） |

实现：`lib/g1_mujoco_viz.py`。

---

## 相关工具

| 命令 | 干什么 |
|------|--------|
| `bash tool/check_g1_connection.sh [网卡]` | 只读 lowstate |
| 根目录 [README](../README.md) | 全部指令速查 |
