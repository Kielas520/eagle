# 当前待办

## 进行中

- [ ] Phase 4 骨架：`app/unload_once.py` 抓取执行入口（先用 mock 写 + 验证，真机到场切 real）
- [ ] Phase 1 收尾：位姿回放脚本（读 `unload_poses.json` → movej 序列）

## 等待中（阻塞）

- [ ] 真机 `--yes` 小幅度联调（阻塞原因：不在现场）
- [ ] 手眼标定（阻塞原因：需要 Kinect + 真机）
- [ ] 视觉检测移植（阻塞原因：需要 Kinect + 真机 + 标定结果）

## 近期计划（本周）

- [ ] 对着 Embodied `src/grasp/executor.py` 的流程语义，写 Unload 版执行层
- [ ] 用 mock 模式验证 "home → 开手 → 逼近 → 抓 → 放 → home" 完整链路
- [ ] 更新 docs/README.md 索引
