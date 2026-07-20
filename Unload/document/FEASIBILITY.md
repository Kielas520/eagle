# G1D + Dex3 下料方案可行性

## 结论

**可行，但不是把 Embodied 换个 IP 就能跑。**  
视觉与「标定→检测→规划→执行→回位」流程可对齐上料区；**运动控制与末端必须按宇树 DDS/Dex3 重做**。`data_collection` 能提供 G1D/Dex3 控制样板，**不能**提供 Kinect 手眼与视觉抓取。

## 为什么可行

1. **上料区已验证**：Kinect + 手眼 JSON + 检测/yaw/可达预检 + dry-run/`--yes` 工程化路径成熟，下料可镜像同一节奏。  
2. **G1D 有可用控制面**：`unitree_sdk2_python` + `rt/arm_sdk`（推荐只控臂）或 `rt/lowcmd`；G1D 用 **G1_23** 双臂配置（勿当 G1_29 全身 loco 乱用）。  
3. **Dex3 有现成 DDS 封装**：`Dex3_1_Controller`（左右 `rt/dex3/*/cmd|state`，每手 7DoF），可从 `data_collection/third_party` 抄接口，再做成「开合/捏盒」原语。  
4. **工位几何清晰**：上料在传送带前、下料在传送带下半——适合独立 home/via/place 点位与独立手眼（或共相机分外参），与 TRON2 进程互不抢控制权。

## 主要风险与缺口

| 风险 | 说明 | 缓解 |
|------|------|------|
| **无笛卡尔 MoveP** | TRON2 有 WS MoveP；G1 侧多为关节 PD / arm_sdk。边走边转、沿长边逼近需自研 IK 或示教路点。 | 先期用示教关节轨迹 + 少量笛卡尔；再上 IK。 |
| **Dex3 ≠ 二指爪** | 闭合不再是 `opening%`，要指尖构型/力控或开合原语；抓纸盒短边策略需重标定。 | 先做「预成型→到位→合手→提起」状态机。 |
| **控制权独占** | `rt/arm_sdk` / `rt/lowcmd` 不能与其它进程并行抢。 | 下料 PC 独立网卡与进程；启动检查。 |
| **data_collection 手型不一致** | 主仓录放是 BrainCo，不是 Dex3。 | 只引用 third_party 里 Dex3/G1_23，勿抄 BrainCo topic。 |
| **无现成视觉抓取** | data_collection 无 Kinect/手眼/抓取规划。 | 手眼与检测对齐 Embodied 流程，在 Unload 内重写执行层。 |
| **传送带时序** | 下料区动态目标、节拍、与上料错峰。 | 先静态桌面/停带验证，再上流水。 |
| **安全** | G1 力更大；Dex3 夹持异常。 | 关节限位、工作空间盒、急停、dry-run。 |

## 建议架构（与 Embodied 隔离）

```text
eagle/
├── Embodied/          # TRON2 上料（保持不动）
└── Unload/            # 本目录：G1D 下料
    ├── document/
    ├── run/           # 入口脚本
    ├── tool/          # params / shell / 标定脚本
    ├── lib/           # g1 / dex3 / vision 适配（可少量 import 思路，不依赖 TRON WS）
    └── calibration/handeye/
```

共享原则：

- **不** `import` Embodied 里的 `grasp_execute` / TRON WebSocket。  
- 手眼 JSON 格式可与 Embodied 兼容（`position` + `orientation` xyzw），文件放在 `Unload/calibration/`。  
- 检测模型路径可复用本机 LocateAnything/YOLO 权重，逻辑在 Unload 内复制或抽公共包（后期再抽，初期复制更稳）。

## 控制栈推荐（第一期）

1. **网卡 + DDS**：CycloneDDS + `ChannelFactoryInitialize`（对齐 data_collection `env.sh`，改成本机路径）。  
2. **臂**：`rt/arm_sdk` + G1_23（参考 `g1_arm7_sdk_dds_example` / `G1_23_ArmController`）。  
3. **手**：`Dex3_1_Controller`，封装 `open()` / `grasp_box()` / `release()`。  
4. **视觉**：Kinect pyk4a → 检测 → 手眼 → base；规划先用示教 via + 简单接近，再迭代 close_box_yaw 类策略。  
5. **流程**：home → 识别下料位目标 → 逼近 → Dex3 抓 → via → 放置位松手 → home（语义对齐上料，点位不同）。
