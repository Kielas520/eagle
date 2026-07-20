# Unload 待办与实施顺序

总原则：**先打通「能连上、能动、能开合」→ 再手眼与视觉 → 再整段下料闭环 → 最后传送带节拍。**

---

## Phase 0 — 环境与隔离（本周可完成）

- [x] 在 `eagle/Unload/` 建独立目录，与 `Embodied/` 隔离
- [x] 安装脚本：`tools/setup/setup_sdk.sh` + `tools/setup/verify_sdk.sh` + `env.sh`
- [x] 文档记录：[DEV.md](../design/DEV.md)（安全 / 仿真 / MoveJ·MoveP / 日志）
- [x] 本机执行安装并通过 `verify_sdk.sh`（DDS OK；pinocchio 在 conda `lerobot`）
- [x] `requirements.txt` / `requirements-sim.txt` 异地复现
- [ ] 写清网络拓扑：G1D / 工控机网卡 / Kinect USB / 是否与上料机同网段
- [x] 参考实现落到 `Unload/lib/`（自研封装，对齐 xr_teleoperate G1_23 / Dex3，不依赖 BrainCo）

## Phase 1 — 机器人最小闭环（无视觉）

- [x] `tools/teach/check_g1_connection.sh`：lowstate 心跳（只读）
- [x] `src/robot/core/arm.py`：`movej` / `movep`；模式 `dry_run` | `sim` | `real`
- [x] `src/ik/core/g1_ik.py`：Pinocchio + CasADi G1_23 IK
- [x] `src/robot/core/hand.py`：开合原语 `open` / `grasp_box` / `release`
- [x] `app/sim_ik_smoke.py`：仿真 IK smoke（已本地跑通）
- [x] `app/smoke_arm_hand.py`：home → 抬臂 → Dex3 → movep → home（`--sim` / `--yes`）
- [x] 安全：默认 dry-run、工作空间盒、关节 clip、Ctrl+C 停插值；真机需 `--yes`
- [x] `tools/teach/read_joints.py` / `tools/teach/read_joints.sh`：只读臂+Dex3，`--teach` 写原子动作 JSON
- [ ] 真机 `--yes` 小幅度联调（现场）
- [ ] 用 `unload_poses.json` 串 home→via→place 回放脚本

## Phase 2 — Kinect 与手眼（对齐上料节奏）

- [ ] Kinect 独占约定（与 ROS bringup / pyk4a 互斥，写进文档）
- [ ] 手眼采集脚本（可参考 Embodied `tron_handeye_*`，FK 改为 G1 TCP）
- [ ] 产出 `calibration/handeye/**/*_calibration.json`（格式尽量兼容 Embodied）
- [ ] `docs/CALIB_TO_UNLOAD.md`：calib → ROI → dry-run → `--yes` 一页纸流程

## Phase 3 — 视觉检测与点位

- [ ] 复用/移植检测：LocateAnything 或 YOLO（下料区 text/class 单独配）
- [ ] `tools/unload_params.json`：ROI、Z 限位、实用前伸、yaw 预检等
- [ ] 示教 `unload_home.json`：home / pick_via / place / place_via
- [ ] dry-run：只打印 base XYZ 与规划，不动臂

## Phase 4 — 下料执行闭环（静态）

- [ ] `src/robot/core/unload_execute.py`：home → 开手 → 逼近（先示教点或简单 MoveJ 序列）→ 合手 → via → place → 松手 → home
- [ ] `tools/unload.sh` + `app/unload_once.py`（`--preview` / `--loop` / `--yes`）
- [ ] 静态桌面或停带目标：连续抓放成功率统计
- [ ] 日志精简模式（对齐上料经验，便于排障）

## Phase 5 — 逼近策略增强（可选）

- [ ] 若需斜盒：移植 yaw / close_box 思路，但执行改为 G1 关节或自研 IK
- [ ] Dex3 针对纸盒短边的捏取构型标定
- [ ] 可达预检（X/yaw）在识别阶段跳过不可达目标

## Phase 6 — 传送带与产线

- [ ] 传送带速度/触发（光电或视觉）与抓取窗口
- [ ] 与上料区错峰、互锁（禁止同时进危险区）
- [ ] 异常：丢件检测、重试次数、人工复位流程
- [ ] 现场 BRINGUP 清单与急停演练

---

## 建议优先级（一句话）

`0 环境 → 1 臂+Dex3 smoke → 2 手眼 → 3 检测+参数 → 4 静态闭环 → 5 策略 → 6 流水线`

未完成 Phase 1 前，不要并行大改视觉；未完成 Phase 4 前，不要上传送带动态抓取。
