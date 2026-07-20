# 人形机器人开发文档集

> 通用方法论，与机器人品牌无关。适用于任何「需要自己写运控层」的开发场景。

---

## 阅读路线

### 如果你没接触过机器人

**顺序读**：

1. [ROBOT_INTRO.md](ROBOT_INTRO.md) — 从零开始，硬件 → 运动学 → 控制栈 → 开发流程 → 安全 → 成长路径
2. [CONTROL_BASIC.md](CONTROL_BASIC.md) — 运控层应该暴露什么、开发纪律、接手新机器人的 checklist
3. [METHODOLOGY.md](METHODOLOGY.md) — 完整开发方法论（安全前置 → SDK 评估 → sim2real → 接口隔离）

### 如果你已经在一台机器人上跑通过 moveJ/moveP

**跳着读**：

1. [CONTROL_ADVANCED.md](CONTROL_ADVANCED.md) — 异步控制、状态机/行为树、错误分类恢复、闭环架构、力控过渡
2. [METHODOLOGY.md](METHODOLOGY.md) — 对照检查你踩过哪些坑

---

## 文档清单

| 文档 | 定位 | 难度 |
|------|------|------|
| [ROBOT_INTRO.md](ROBOT_INTRO.md) | 机器人开发完整入门 | 入门 |
| [CONTROL_BASIC.md](CONTROL_BASIC.md) | 上层运控开发方法论（初级） | 初级 |
| [CONTROL_ADVANCED.md](CONTROL_ADVANCED.md) | 上层运控开发方法论（高级） | 高级 |
| [CONTROL_PIPELINE.md](CONTROL_PIPELINE.md) | 控制链路全解析（moveP→IK→moveJ→插值→DDS→PD→电流闭环） | 中级 |
| [METHODOLOGY.md](METHODOLOGY.md) | sim2real 开发全流程方法论 | 中级 |
