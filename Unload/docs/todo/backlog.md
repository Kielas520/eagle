# 积压任务

## 高优先级

- [ ] 手眼采集脚本（参考 Embodied `tron_handeye_*`，FK 改为 G1 TCP）
- [ ] `calibration/handeye/**/*_calibration.json`
- [ ] `docs/guides/CALIB_TO_UNLOAD.md`：calib → ROI → dry-run → `--yes` 一页纸流程
- [ ] 复用/移植检测模型（LocateAnything / YOLO，下料区 text/class 单独配）
- [ ] `tools/unload_params.json`：ROI、Z 限位、实用前伸、yaw 预检

## 中优先级

- [ ] 示教 `unload_home.json`：home / pick_via / place / place_via 实机点位
- [ ] 静态桌面或停带目标：连续抓放成功率统计
- [ ] Dex3 针对纸盒短边的捏取构型标定
- [ ] 可达预检（X/yaw）在识别阶段跳过不可达目标
- [ ] 传送带速度/触发（光电或视觉）与抓取窗口

## 低优先级

- [ ] 网络拓扑文档：G1D / 工控机网卡 / Kinect USB / 是否与上料机同网段
- [ ] 与上料区错峰、互锁（禁止同时进危险区）
- [ ] 异常：丢件检测、重试次数、人工复位流程
- [ ] 现场 BRINGUP 清单与急停演练

## 想法/探索

- [ ] 异步 movej：运行中可更新目标（视觉伺服）
- [ ] 力控 `grasp_with_force`（Dex3 力矩反馈）
- [ ] 行为树替代线性序列（Phase 6 传送带阶段再评估）
