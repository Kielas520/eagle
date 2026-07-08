# 系统架构与数据流

Embodied 目录下 Kinect + LocateAnything 本地推理的整体结构、模块关系与数据流向说明。

相关文档：[SCRIPTS.md](SCRIPTS.md)（启动方式）· [DEV_NOTES.md](DEV_NOTES.md)（故障与日志）

---

## 1. 总体结构

本系统围绕 **LocateAnything-3B** 做两类任务：

| 链路 | 入口脚本 | 特点 |
|------|----------|------|
| **离线成片** | `tool/record_kinect.py` → `tool/detect_video.py` | 效果最接近官方 Demo，不受实时延迟约束 |
| **实时预览（VLM）** | `run/detect_kinect_live.py` / `run/detect_kinect_live_3d.py` | Kinect + LocateAnything + OSTrack |
| **实时预览（YOLO）** | `run/detect_kinect_live_yolo.py` / `run/detect_kinect_live_yolo_3d.py` | Kinect + YOLO + ByteTrack/DeepSORT，无 VLM |

辅助脚本：`tool/detect_by_text.py`（单图验证）、`lib/locateanything_worker.py`（Worker API）、`tool/locateanything_server.py`（HTTP 服务）。

```
┌─────────────────────────────────────────────────────────────────┐
│                        Embodied/                                │
├─────────────────────────────────────────────────────────────────┤
│  run/ — 实时检测入口                                             │
│    detect_kinect_live*.py                                        │
├─────────────────────────────────────────────────────────────────┤
│  tool/ — 辅助工具                                                │
│    record_kinect.py  detect_video.py  detect_by_text.py         │
│    locateanything_server.py                                      │
├─────────────────────────────────────────────────────────────────┤
│  lib/ — 共享库                                                   │
│    locateanything_worker.py  ostrack_tracker_manager.py         │
│    yolo_multitrack.py  bbox_kalman.py  kinect_utils.py          │
├─────────────────────────────────────────────────────────────────┤
│  外部依赖                                                         │
│    Azure Kinect (pyk4a) · PyTorch · flash-attn · OSTrack 仓库     │
└─────────────────────────────────────────────────────────────────┘
```

---

## 2. 离线链路（推荐成片）

### 2.1 数据流

```
Azure Kinect DK
      │  BGRA 720P @ 30fps
      ▼
record_kinect.py
      │  H.264 MP4
      ▼
examples/kinect_YYYYMMDD_HHMMSS.mp4
      │  逐帧 / 隔帧读取
      ▼
detect_video.py
      │
      ├─ infer_boxes() ──► LocateAnythingWorker.ground_multi()
      │                         │
      │                    VLM ~300ms/次（瓶颈，但不影响输出 fps）
      │
      ├─ 中间帧复用上一帧框（--infer-every N）
      │
      └─ draw_boxes() ──► MP4 输出（原视频时间轴，流畅）
```

### 2.2 为何离线更「顺」

- 输出视频按 **源视频 fps** 写帧，推理慢只影响 **总处理时间**，不影响成片帧率
- 可在后处理阶段「假装」每帧都有框（复用或插值），观众看到的是完整 30fps 时间轴
- **实时链路无法做这种时间轴重采样**，必须跟墙钟

---

## 3. 实时链路（detect_kinect_live.py）

### 3.1 分层架构

实时预览采用 **「慢检测 + 快追踪 + 显示前馈」** 三层：

```
┌──────────────┐     ┌──────────────┐     ┌──────────────┐     ┌──────────┐
│   Kinect     │────►│     VLM      │────►│   Tracker    │────►│  Kalman  │──► 显示
│  30fps 取流  │     │  ~300ms/次   │     │  ~7ms/帧     │     │  前馈    │
└──────────────┘     └──────────────┘     └──────────────┘     └──────────┘
     每帧               周期性校正            每帧更新框           仅改显示框
```

| 层 | 模块 | 输入 | 输出 | 频率 |
|----|------|------|------|------|
| 语义检测 | `LocateAnythingWorker` | RGB 帧 + TEXT | bbox 列表 | ~3 Hz（受 VLM 限制） |
| 中间帧追踪 | OSTrack / CSRT / none | BGR 帧 + init bbox | 更新 bbox | 30 Hz |
| 显示前馈 | `BBoxKalmanManager` | 观测 bbox | 提前量 bbox | 30 Hz |

### 3.2 线程模型

```
┌─────────────────────────────────────────────────────────────────┐
│  主线程                                                          │
│    k4a.get_capture() → frame_bgr / frame_rgb                    │
│    infer_thread.submit(frame_rgb)     # 非阻塞，只交最新帧         │
│    tracker.update(frame_bgr)          # 每帧                     │
│    kalman.apply(raw_boxes)            # 每帧                     │
│    draw_overlay → tkinter 显示                                    │
└─────────────────────────────────────────────────────────────────┘
                              │
                              │ submit / snapshot
                              ▼
┌─────────────────────────────────────────────────────────────────┐
│  LiveInferenceThread（后台 daemon 线程）                          │
│    循环：取 pending 帧 → infer_boxes() → 更新 boxes/points       │
│    GPU：LocateAnything 3B（与 OSTrack 分时占用）                  │
└─────────────────────────────────────────────────────────────────┘
```

- VLM 推理 **不阻塞** 主线程取流与显示
- 推理进行中时跳过新任务，完成后取 **最新 pending 帧**
- OSTrack / Kalman 在主线程、每相机帧执行

### 3.3 单帧数据流（详细）

```mermaid
flowchart TD
    A[Kinect get_capture] --> B[BGRA → BGR / RGB]
    B --> C[submit RGB → 推理线程]
    B --> D{tracker.active?}
    C --> E[snapshot det_boxes]
    E --> F{VLM 刚完成?}
    F -->|是| G[tracker.reset bbox]
    F -->|否| D
    G --> D
    D -->|ostrack/csrt| H[tracker.update → raw_boxes]
    D -->|none| I[raw_boxes = det_boxes]
    H --> J{USE_KALMAN?}
    I --> J
    J -->|是| K[kalman.apply → display_boxes]
    J -->|否| L[display_boxes = raw_boxes]
    K --> M[PIL 画框 + tkinter]
    L --> M
```

### 3.4 时间轴（单物体移动）

```
时间(ms)    0      33     66    ...    300    333    366
相机帧      F0     F1     F2    ...    F9     F10    F11
VLM         [======== infer ========]         [==== infer ====
OSTrack     -      upd    upd    ...    reset  upd    upd
Kalman      -      KF     KF     ...    KF     KF     KF
显示框      无/旧  跟动   跟动   ...    校正   跟动   跟动+前馈
```

- **无追踪器**：VLM 间隔内框 **冻结**，Kalman 可对冻结观测做前馈（效果有限）
- **有 OSTrack**：每帧更新；VLM 每 ~300ms **reset** 校正漂移
- **有 Kalman**：在 OSTrack 观测上再打 **~120ms 提前量**（hybrid 默认）

### 3.5 YOLO 备选链路（detect_kinect_live_yolo*.py）

与 VLM 管线并行，**每帧** YOLO 检测 + 多目标跟踪，无后台推理线程：

```
Kinect 30fps → YOLO 检测 (~5–15ms) → ByteTrack/DeepSORT → Kalman → 显示 / 3D / ROS
```

| 组件 | 配置参数 | 权重 / 路径 |
|------|----------|-------------|
| YOLO | `YOLO_MODEL` | 推荐 `/home/bbncf305/models/yolo/yolov8n.pt`；短名自动下载到 `weights/` |
| DeepSORT ReID | — | 随 `deep-sort-realtime` pip 包安装 |
| ByteTrack | — | 无权重 |
| Kinect 内参 | — | 设备自动读取 |

详见 [SCRIPTS.md — YOLO 管线](SCRIPTS.md#yolo--bytetrackdeepsort-备选管线)。

---

## 4. 模块说明

### 4.1 locateanything_worker.py

| 项目 | 说明 |
|------|------|
| 职责 | 加载 LocateAnything-3B，封装 `ground_multi` / `detect` 等 |
| 输入 | PIL RGB 图像 + 自然语言 prompt |
| 输出 | 模型 answer 字符串 → `parse_boxes()` 得像素坐标 |
| 推理后端 | 非 Hopper GPU 强制 **sdpa**（见 DEV_NOTES） |
| 批量模式 | `use_batch_runtime=True` + `la_flash`（实时未启用） |

### 4.2 ostrack_tracker_manager.py

| 项目 | 说明 |
|------|------|
| 职责 | 封装 Magpie `tracking_pkg.core.OSTrackModel` |
| 接口 | `reset(frame_bgr, boxes)` / `update(frame_bgr) → boxes` |
| 多目标 | 每个 bbox 一个 OSTrack session，`track_batch` 批量推理 |
| 依赖 | `~/OSTrack` 仓库 + ModelScope 权重 + conda 环境变量 |

### 4.3 yolo_multitrack.py

| 项目 | 说明 |
|------|------|
| 职责 | YOLO 检测 + ByteTrack / DeepSORT 多目标关联 |
| 入口脚本 | `detect_kinect_live_yolo.py` / `detect_kinect_live_yolo_3d.py` |
| YOLO 权重 | 脚本 `YOLO_MODEL`，推荐 `/home/bbncf305/models/yolo/*.pt` |
| DeepSORT ReID | pip 包内置 MobileNet，路径无需配置 |
| 输出 | `{"x1","y1","x2","y2","track_id","class_name",...}` |

### 4.4 bbox_kalman.py

| 项目 | 说明 |
|------|------|
| 职责 | 2D 框恒定速度 Kalman + 前馈（参考 Magpie Kalman3D） |
| 状态 | `[cx, cy, w, h, vx, vy, vw, vh]` |
| 前馈 | `display = last_obs + velocity × lead_time` |
| 模式 | `hybrid` = `manual_time` + 实测帧间隔 |
| 范围 | **仅影响显示**；不改 VLM / OSTrack 内部状态 |

### 4.5 kinect_utils.py

| 项目 | 说明 |
|------|------|
| 职责 | pyk4a 封装，按 serial 打开 Kinect |
| 输出 | 720P 彩色 BGRA（脚本内转 BGR） |
| 深度 | 当前脚本 **未使用** 深度流 |

---

## 5. 数据格式

### 5.1 检测框（全链路统一）

```python
{"x1": float, "y1": float, "x2": float, "y2": float}  # 像素坐标，左上/右下
```

- VLM 输出归一化 0–1000 → `parse_boxes()` 映射到图像宽高
- OSTrack 内部用 `(x, y, w, h)`，封装层自动转换

### 5.2 VLM 推理缩放

```
Kinect 1280×720 ──► INFER_SCALE=0.6 ──► 768×432 送入 VLM
                              │
                              └── 框坐标映射回原图尺寸
```

### 5.3 多目标

- VLM `MODE=phrase` 可返回多个 `<box>...</box>`
- 每个框独立 OSTrack session + 独立 Kalman 滤波器
- UI 标签均为同一 `TEXT`，**不显示 track id**

---

## 6. GPU 与资源

| 组件 | 显存（约） | 运行线程 |
|------|-----------|----------|
| LocateAnything-3B | ~6 GB | 推理线程 |
| OSTrack ViT-B/256 | ~1–2 GB | 主线程 |
| flash-attn | 视觉端加速 | VLM 内 |
| Kalman | CPU，可忽略 | 主线程 |

RTX 3090 24GB 可同时加载 VLM + OSTrack。  
首次 OSTrack init ~190ms；VLM 首帧含模型已加载。

---

## 7. 与 Magpie 机器人栈对比

Magpie 是完整 ROS2 抓取栈；Embodied 复用了其部分算法，但架构更轻：

```
Magpie（机器人）                         Embodied（2D 预览）
─────────────────                       ─────────────────
VLM (Qwen3-VL)                          LocateAnything-3B
      │                                       │
      ▼                                       ▼
tracking_pkg (OSTrack)        ═══════►  ostrack_tracker_manager.py
      │                                       │
      ▼                                       ✗ 无 depth/TF
object_pose_pkg (3D)                              │
      │                                       ▼
      ▼                                 bbox_kalman.py (2D 前馈)
kalman_predictor (Kalman6D, 3D)         ═══════ 思路同源，维度不同
      │
      ▼
global_planner → UR5 机械臂              ✗ 无机械臂
```

| 能力 | Magpie | Embodied |
|------|--------|----------|
| 2D 追踪 | OSTrack ROS 节点 | 同算法，进程内调用 |
| 3D 位姿 | 深度 + 标定 + TF | 未实现 |
| 卡尔曼 | 3D 前馈抓未来位姿 | 2D 前馈改善预览 |
| 通信 | ROS2 topic/service | 单进程，无 ROS |

若未来接机械臂，可沿 Magpie 路径补 **深度 → object_pose → Kalman6D**。  
当前目标平台为逐际 **TRON2 双臂**（只读验证脚本见 [TRON2.md](TRON2.md)），控制层尚未接入。

---

## 8. 配置与数据流关系

```
detect_kinect_live.py 顶部配置
│
├─ TEXT / MODE ──────────────► VLM prompt 与解析方式
├─ INFER_EVERY / INFER_SCALE ► VLM 频率与输入分辨率
├─ TRACKER ─────────────────► none | csrt | ostrack
├─ OSTRACK_* ───────────────► 追踪权重与设备
├─ USE_KALMAN / KALMAN_* ───► 显示前馈开关与提前量
└─ CAMERA_FPS ───────────────► 取流与显示节奏
```

**调参逻辑**：

| 目标 | 调整 |
|------|------|
| 认得更准 | ↑ `INFER_SCALE`，↓ `INFER_EVERY` |
| VLM 更省 GPU | ↑ `INFER_EVERY`，↓ `INFER_SCALE` |
| 中间帧跟手 | `TRACKER=ostrack` |
| 显示少滞后 | `USE_KALMAN=True`，微调 `KALMAN_MANUAL_TIME` |
| 最接近官方 Demo | 离线 `detect_video.py` |

---

## 9. 文件依赖图

```
run/detect_kinect_live.py
├── lib/kinect_utils.py          (Kinect)
├── tool/detect_video.py         (infer_boxes, open_video_writer)
├── lib/locateanything_worker.py (VLM)
├── lib/ostrack_tracker_manager.py  [TRACKER=ostrack]
│   └── Magpie/tracking_pkg/core/ostrack_tracker.py
│       └── ~/OSTrack/
└── lib/bbox_kalman.py           [USE_KALMAN]

tool/detect_video.py
├── tool/detect_by_text.py       (draw_boxes)
└── lib/locateanything_worker.py

tool/record_kinect.py
├── lib/kinect_utils.py
└── tool/detect_video.py         (open_video_writer)
```

---

## 10. 扩展方向（未实现）

| 方向 | 说明 |
|------|------|
| Kinect 深度 + 3D | 复用 Magpie `object_pose_pkg` + `Kalman6D` |
| TRON2 控制层 | WebSocket `request_movep` + 二指夹爪，对接感知结果；见 [TRON2.md](TRON2.md) |
| Track ID 显示 | VLM reset 时 IoU 匹配，UI 显示 #1/#2 |
| la_flash 批量 | 改 `detect_video.py` 攒 batch，实时单帧收益小 |
| ROS2 发布 | 将 bbox 发布为 `vision_msgs/Detection2D` |

---

## 相关文档

- [TRON2.md](TRON2.md) — TRON2 双臂集成指南
- [SCRIPTS.md](SCRIPTS.md) — 各脚本启动命令与参数
- [DEV_NOTES.md](DEV_NOTES.md) — 日志字段、故障排查、环境快照
