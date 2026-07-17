# 脚本启动指南

本目录下的 Kinect + LocateAnything 推理脚本说明。工作目录均为 `Embodied/`。

**全量 Bringup（含 YOLO、VLM、ROS、TRON2、手眼标定等全部脚本）→ [BRINGUP.md](BRINGUP.md)**

## 目录结构

```
Embodied/
├── run/          # 实时检测入口（Kinect 在线）
│   ├── detect_kinect_live.py
│   ├── detect_kinect_live_3d.py
│   ├── detect_kinect_live_yolo.py
│   └── detect_kinect_live_yolo_3d.py
├── tool/         # 辅助工具（录制、离线检测、抽帧、训练、HTTP 服务）
│   ├── record_kinect.py
│   ├── detect_video.py
│   ├── detect_by_text.py
│   ├── export_video_frames.py
│   ├── download_yolo_weights.py
│   ├── locateanything_server.py
│   ├── train_yolo_mouse.sh
│   ├── read_joints.sh              # TRON2 只读关节角
│   ├── read_gripper.sh             # TRON2 只读二指夹爪
│   ├── test_gripper.sh             # TRON2 夹爪开合测试（会运动）
│   ├── mirror_real_to_sim.sh       # 真机姿态 → RViz 仿真镜像
│   ├── tron_handeye_bringup.sh     # 手眼标定 bringup（Kinect+ArUco+TCP）
│   ├── tron_handeye_calibrate.sh   # 手眼标定采集（结果→calib_data/）
│   ├── tron_handeye_apply_tf.sh    # 加载标定 JSON → 静态 TF
│   ├── tron_read_joint_state_ws.py
│   ├── tron_read_joint_state.py
│   ├── tron_read_gripper_state_ws.py
│   └── tron_read_gripper_state.py
├── lib/          # 共享库（被 run/、tool/ 引用）
│   ├── emb_path.py
│   ├── yolo_multitrack.py
│   ├── bbox_kalman.py
│   ├── business_track_manager.py
│   ├── kinect_utils.py
│   ├── kinect_depth_utils.py
│   ├── ros_publisher.py
│   ├── locateanything_worker.py
│   └── ...
├── datasets/     # YOLO 数据集配置
├── document/     # 文档
└── shell/        # 服务部署脚本
```

所有 `.py` 均在子目录内；工作目录固定为 `Embodied/`，`run/` 与 `tool/` 脚本启动时会自动加载 `lib/emb_path.py` 配置 import 路径。

## 环境准备

```bash
conda activate locateanything
cd /home/qingyan/eagle/Embodied
```

| 依赖 | 说明 |
|------|------|
| conda 环境 | `locateanything`（Python 3.10，PyTorch 2.6+cu124） |
| 模型 | `/home/qingyan/models/LocateAnything-3B` |
| Kinect | Azure Kinect DK，序列号 `000030413612`，USB 3.0 + 电源 |
| flash-attn | 已源码编译安装（2.7.4.post1）；详见 [DEV_NOTES.md](DEV_NOTES.md) |
| OSTrack | 已配置于 `locateanything`；`conda activate` 后自动加载环境变量 |
| 实时追踪 | `ostrack_tracker_manager.py`（Magpie OSTrack 封装） |
| 2D 前馈 | `bbox_kalman.py`（可选，预览框打提前量） |

**日常运行 `run/detect_kinect_live.py` / `tool/detect_video.py` 无需设置 `PYTHONPATH`。**

可选：启用 `la_flash` 批量推理时：

```bash
export PYTHONPATH=/home/qingyan/models/LocateAnything-3B:$PYTHONPATH
```

---

## 推荐工作流

```
Kinect 录制 → 离线检测（效果最接近官方 Demo）
     │                    │
tool/record_kinect.py    tool/detect_video.py
     │                    │
     └──── MP4 ───────────┘

实时预览（三层：VLM + 追踪 + 卡尔曼前馈）
run/detect_kinect_live.py
     VLM (~300ms) → OSTrack (~7ms/帧) → Kalman 前馈（可选）

备选实时预览（YOLO + 多目标跟踪，不依赖 VLM）
run/detect_kinect_live_yolo.py / run/detect_kinect_live_yolo_3d.py
     YOLO (~5–15ms) → ByteTrack/DeepSORT → Kalman 前馈（可选）→ 深度 3D（3d 版）
```

离线链路输出时间轴可重采样，推理慢不影响成片 fps。  
实时链路 VLM 仍是瓶颈；**OSTrack** 负责中间帧跟框，**卡尔曼** 负责显示层打提前量（仅影响预览，不改检测逻辑）。

---

## 脚本一览

| 脚本 | 用途 | 参数方式 |
|------|------|----------|
| `tool/detect_by_text.py` | 单张图片 + 文字 → 检测框 | 命令行 |
| `tool/detect_video.py` | MP4 离线逐帧/隔帧检测 → 带框视频 | 命令行 |
| `tool/record_kinect.py` | Kinect 彩色流录制 MP4 | 文件顶部配置 |
| `run/detect_kinect_live.py` | Kinect 实时取流 + VLM + 追踪 + 预览 | 文件顶部配置 |
| `run/detect_kinect_live_3d.py` | Kinect 实时 3D（VLM + 追踪 + 深度 + ROS） | 文件顶部配置 + `--ros` |
| `run/detect_kinect_live_yolo.py` | Kinect 实时 YOLO + ByteTrack/DeepSORT（2D） | 文件顶部配置 |
| `run/detect_kinect_live_yolo_3d.py` | Kinect 实时 YOLO + 跟踪 + 深度 3D + ROS | 文件顶部配置 + `--ros` |
| `lib/yolo_multitrack.py` | YOLO 检测 + DeepSORT/ByteTrack 封装 | 库 |
| `requirements-yolo-track.txt` | YOLO 跟踪管线可选依赖 | pip install |
| `tool/export_video_frames.py` | MP4 抽帧用于 YOLO 标注 | 命令行 |
| `datasets/mouse/data.yaml` | 鼠标检测数据集配置模板 | 编辑 path |
| `tool/train_yolo_mouse.sh` | YOLO 微调训练脚本 | bash |
| `document/YOLO_TRAIN.md` | **数据集采集与训练完整指南** | 文档 |
| `lib/ostrack_tracker_manager.py` | OSTrack 追踪器封装（被 live 脚本引用） | 库 |
| `lib/bbox_kalman.py` | 2D 框卡尔曼前馈（被 live 脚本引用） | 库 |
| `lib/locateanything_worker.py` | Worker API 示例（含 batch 模式） | 直接运行看 demo |
| `tool/locateanything_server.py` | LocateAnything HTTP 服务（远程 VLM） | 命令行 / shell |
| `tool/read_joints.sh` | TRON2 只读关节角（WebSocket / 底层 SDK） | bash |
| `tool/read_gripper.sh` | TRON2 只读二指夹爪状态 | bash |
| `tool/test_gripper.sh` | TRON2 二指夹爪开合测试（**会运动**） | bash + `--yes` |
| `tool/mirror_real_to_sim.sh` | 真机关节/TCP → RViz 仿真镜像（只读） | bash |
| `tool/tron_test_gripper_ws.py` | WebSocket `request_set_limx_2fclaw_cmd` | 命令行 |
| `tool/tron_read_joint_state_ws.py` | 上层 WebSocket `request_get_joint_state` | 命令行 |
| `tool/tron_read_gripper_state_ws.py` | 上层 WebSocket `request_get_limx_2fclaw_state` | 命令行 |
| `requirements-tron2.txt` | TRON2 只读工具可选依赖 | pip install |

---

## detect_by_text.py — 单图检测

无需相机，快速验证模型与查询词。

```bash
python tool/detect_by_text.py \
  --image /path/to/image.jpg \
  --text "鼠标" \
  --mode phrase \
  --output result.jpg \
  --json result.json
```

| 参数 | 默认 | 说明 |
|------|------|------|
| `--image` | 模型自带示例图 | 输入图片路径 |
| `--text` | `person` | 自然语言查询或类别名 |
| `--mode` | `phrase` | `phrase`：自然语言；`category`：逗号分隔类别 |
| `--model` | `LocateAnything-3B` 路径 | 模型目录 |
| `--output` | `<stem>_detected.jpg` | 可视化输出 |
| `--json` | 无 | 框坐标 JSON |

---

## detect_video.py — 离线视频检测

**推荐用于 Kinect 成片处理**，效果接近官方 Demo。

```bash
# 基本用法
python tool/detect_video.py \
  --video examples/kinect_20250630_120000.mp4 \
  --text "鼠标" \
  --mode phrase \
  --infer-every 3 \
  --verbose-model

# 指定输出
python tool/detect_video.py \
  --video examples/shubiao.mp4 \
  --text mouse \
  --output examples/shubiao_out.mp4 \
  --json examples/shubiao_detected.jsonl
```

| 参数 | 默认 | 说明 |
|------|------|------|
| `--video` | `examples/shubiao.mp4` | 输入 MP4 |
| `--text` | `mouse` | 检测目标描述 |
| `--mode` | `phrase` | `phrase` / `category` |
| `--infer-every` | `3` | 每 N 帧推理一次，中间帧复用上一帧框 |
| `--max-frames` | `0` | 最多处理帧数，0=全部 |
| `--start-frame` | `0` | 跳过前 N 帧 |
| `--verbose-model` | 关 | 打印模型内部 `Statistic Info` |
| `--output` | `<stem>_detected.mp4` | 输出视频（优先 ffmpeg H.264） |

终端日志示例：

```
[infer 1] frame 0: 1 box(es), 0 point(s), 312 ms
[infer 2] frame 3: 1 box(es), 0 point(s), 298 ms
```

---

## record_kinect.py — Kinect 录制

修改文件顶部 **用户配置** 后直接运行：

```bash
python tool/record_kinect.py
```

常用配置项：

| 变量 | 示例 | 说明 |
|------|------|------|
| `KINECT_SERIAL` | `"000030413612"` | 相机序列号 |
| `DEVICE_ID` | `-1` | `-1` 按序列号查找；`≥0` 用固定索引 |
| `CAMERA_FPS` | `30` | 5 / 15 / 30（720P） |
| `RECORD_SECONDS` | `30` | 录制秒数；`0` 录到按 q |
| `OUTPUT_DIR` | `"examples"` | 输出目录 |
| `OUTPUT_NAME` | `None` | `None` → `kinect_YYYYMMDD_HHMMSS.mp4` |

输出：`examples/kinect_*.mp4`，可选同名 `.jpg` 首帧预览。

---

## detect_kinect_live.py — 实时 Kinect 检测

修改文件顶部 **用户配置** 后直接运行：

```bash
conda activate locateanything
cd /home/qingyan/eagle/Embodied
python run/detect_kinect_live.py
```

### 实时链路

```
Kinect 30fps
    ├─ 推理线程：VLM 每 ~300ms → bbox → tracker.reset()
    └─ 主线程：每帧 tracker.update() → [可选] Kalman 前馈 → 显示
```

### 常用配置

| 变量 | 默认 | 说明 |
|------|------|------|
| `TEXT` | `"mouse"` | 检测目标 |
| `MODE` | `"phrase"` | `phrase` / `single` / `category` |
| `MODEL_PATH` | LocateAnything-3B 路径 | 模型目录 |
| `KINECT_SERIAL` | `"000030413612"` | Kinect 序列号 |
| `CAMERA_FPS` | `30` | 彩色流帧率 |
| `INFER_EVERY` | `3` | 至少隔 N 帧发起 VLM（实际周期受 ~300ms 推理限制） |
| `INFER_SCALE` | `0.6` | 推理前缩放（越小越快） |
| `TRACKER` | `"ostrack"` | `none` / `csrt` / `ostrack` |
| `USE_KALMAN` | `True` | 2D 卡尔曼前馈（仅影响显示框） |
| `KALMAN_PREDICT_MODE` | `"hybrid"` | `none` / `manual` / `auto` / `hybrid` |
| `KALMAN_MANUAL_TIME` | `0.12` | 固定提前量（秒） |
| `KALMAN_MAX_JUMP_PX` | `120.0` | VLM 跳变超过该像素则重建滤波器 |
| `NO_DISPLAY` | `False` | `True` 无窗口后台跑 |
| `RECORD_PATH` | `None` | 可选录制带框 MP4 |
| `VERBOSE_MODEL` | `False` | 打印模型内部 `Statistic Info` |

### OSTrack 配置（`TRACKER="ostrack"`）

| 变量 | 说明 |
|------|------|
| `OSTRACK_PATH` | OSTrack 仓库，默认 `~/OSTrack` |
| `OSTRACK_CHECKPOINT` | 权重路径（conda 环境变量可覆盖） |
| `OSTRACK_CONFIG` | `vitb_256_mae_ce_32x4_ep300` |
| `OSTRACK_DEVICE` | `cuda` |

环境变量（`conda activate locateanything` 已写入）：`OSTRACK_PATH`、`OSTRACK_CHECKPOINT`、`MAGPIE_TRACKING_PKG`。

### 追踪器对比

| TRACKER | 中间帧行为 | 耗时（3090） | 适用 |
|---------|-----------|-------------|------|
| `none` | 复用上一帧 VLM 框，物体动则框冻住 | 0 | 调试 VLM |
| `csrt` | OpenCV 每帧更新 | ~5ms | 轻量、易漂移 |
| `ostrack` | OSTrack ViT 每帧更新 | ~7ms（首帧 init ~190ms） | **推荐** |

### 卡尔曼前馈调参

| 场景 | `KALMAN_MANUAL_TIME` |
|------|----------------------|
| `TRACKER=ostrack` | **0.05 ~ 0.12**（补偿显示/追踪小延迟） |
| `TRACKER=none` | **0.25 ~ 0.35**（补偿 VLM ~300ms） |
| 框冲过头 | 减小 manual_time 或 `KALMAN_PREDICT_MODE="manual"` |
| 仍滞后 | 增大 manual_time（如 0.18） |

### 交互与状态栏

- 预览窗口按 **q** 退出；按 **i** 强制 VLM 推理
- 状态栏示例：

```
cap 29.8 fps | infer 3.2 fps | boxes 1 (OSTrack+KF183ms)
```

| 字段 | 含义 |
|------|------|
| `cap` | 相机取流帧率 |
| `infer` | VLM 推理频率（≈ 1000/推理ms） |
| `boxes N` | 当前显示框数量 |
| `OSTrack` | 追踪器类型 |
| `KF183ms` | 卡尔曼 hybrid 提前量 ≈ 183ms |
| `reuse` | 无追踪，复用 VLM 框 |

---

## locateanything_worker.py — Worker API

库文件：`lib/locateanything_worker.py`。作为库被 `run/`、`tool/` 引用，演示运行：

```bash
cd Embodied
PYTHONPATH=lib python lib/locateanything_worker.py
```

Python 调用（标准路径，实时/单帧）：

```python
from locateanything_worker import LocateAnythingWorker
from PIL import Image

worker = LocateAnythingWorker("/home/qingyan/models/LocateAnything-3B")
img = Image.open("test.jpg").convert("RGB")
result = worker.ground_multi(img, "鼠标")
boxes = worker.parse_boxes(result["answer"], img.width, img.height)
```

批量 + la_flash（需 `PYTHONPATH` 指向模型目录）：

```python
worker = LocateAnythingWorker(
    "/home/qingyan/models/LocateAnything-3B",
    use_batch_runtime=True,
    attn="la_flash",
    vision_attn="flash_attention_2",
    scheduler="pipeline",
)
results = worker.detect_batch([(img, ["person", "car"])])
```

---

## 性能参考（RTX 3090 24GB）

| 场景 | 配置 | 耗时 |
|------|------|------|
| VLM 推理 | `INFER_SCALE=0.6` | ~287–324 ms/次 |
| VLM 推理 | `INFER_SCALE=1.0` | ~1059 ms/次 |
| OSTrack 追踪 | 单目标，稳态 | ~7 ms/帧 |
| OSTrack init | 首帧 | ~190 ms |
| CSRT 追踪 | 单目标 | ~5 ms/帧 |
| 卡尔曼前馈 | 纯 CPU | < 1 ms/帧 |

显存：LocateAnything 3B + OSTrack 同开约 **8–10 GB**。

调参建议：

- 实时跟手：`TRACKER=ostrack` + `USE_KALMAN=True`
- 仅 VLM 调试：`TRACKER=none`，`USE_KALMAN=True` 且 `KALMAN_MANUAL_TIME=0.3`
- 离线成片：`tool/record_kinect.py` → `tool/detect_video.py --infer-every 3`
- 精度优先：提高 `INFER_SCALE` 或减小 `INFER_EVERY`

---

## YOLO + ByteTrack/DeepSORT 备选管线

与 LocateAnything 管线**并行独立**，不修改 `detect_kinect_live*.py` 原有逻辑。

### 环境（同一 `locateanything` conda）

```bash
conda activate locateanything
cd /home/qingyan/eagle/Embodied
pip install -r requirements-yolo-track.txt
```

| 依赖 | 用途 |
|------|------|
| `ultralytics` | YOLOv8 检测 |
| `deep-sort-realtime` | DeepSORT（运动 + ReID 外观） |
| `supervision` | ByteTrack（低分框二次匹配，无需 ReID） |

### 模型 / 权重路径

| 组件 | 配置参数 | 推荐路径 | 说明 |
|------|----------|----------|------|
| **YOLO 检测** | `YOLO_MODEL` | `/home/qingyan/models/yolo/yolov8n.pt` | 与 LocateAnything 同级 `models/` 目录；也可用短名 `yolov8n.pt` |
| YOLO 自动下载缓存 | — | `Embodied/weights/` 或 `~/.config/Ultralytics/settings.yaml` 中的 `weights_dir` | 首次用短名时从 GitHub 下载 |
| **DeepSORT ReID** | — | `{conda}/lib/python3.10/site-packages/deep_sort_realtime/embedder/weights/` | 随 pip 包安装，无需配置 |
| **ByteTrack** | — | 无 | 纯算法，无权重文件 |
| **Kinect 深度内参** | — | 设备自动读取 | 无需路径 |

手动下载 YOLO 官方权重示例：

```bash
mkdir -p /home/qingyan/models/yolo
cd /home/qingyan/models/yolo
# 方式 1：Ultralytics CLI
yolo export model=yolov8n.pt  # 或首次 python 脚本自动下载后复制到此目录
# 方式 2：从 GitHub releases 下载 .pt 文件
# https://github.com/ultralytics/assets/releases
```

自训练权重：将 `best.pt` 放到 `models/yolo/`，设 `YOLO_MODEL` 为绝对路径，并修改 `TARGET_CLASSES` 为你的类别名。

### 运行

```bash
# 2D 实时预览
python run/detect_kinect_live_yolo.py

# 3D + ROS（与 run/detect_kinect_live_3d.py 共用 RViz launch）
python run/detect_kinect_live_yolo_3d.py --ros
```

参数均在脚本顶部「用户配置」区修改（无命令行参数，与 `run/detect_kinect_live.py` 风格一致）。

### 参数一览

#### YOLO 检测

| 参数 | 默认 | 说明 |
|------|------|------|
| `YOLO_MODEL` | `yolov8n.pt` | 权重路径，见上表 |
| `YOLO_CONF` | `0.25` | 检测置信度阈值 |
| `YOLO_IOU` | `0.45` | NMS IoU 阈值 |
| `YOLO_DEVICE` | `cuda` | 推理设备；`""` = 自动 |
| `TARGET_CLASSES` | `mouse` | COCO 类名过滤，逗号分隔；`""` = 全部 80 类 |

常用官方权重：`yolov8n.pt`（最快）· `yolov8s.pt` · `yolov8m.pt`（更准）

#### 跟踪器

| 参数 | 默认 | 说明 |
|------|------|------|
| `TRACKER` | `bytetrack` | `bytetrack` 或 `deepsort` |
| `DEEPSORT_MAX_AGE` | `30` | 轨迹丢失后保留帧数 |
| `DEEPSORT_N_INIT` | `3` | 确认新轨迹所需连续帧数 |
| `DEEPSORT_MAX_IOU` | `0.7` | IoU 匹配阈值 |
| `BYTETRACK_THRESH` | `0.5` | 高分检测阈值 |
| `BYTETRACK_BUFFER` | `30` | 丢失轨迹缓冲帧数 |
| `BYTETRACK_MATCH` | `0.8` | 二次匹配 IoU 阈值 |

#### Kinect / 卡尔曼 / 3D（3d 脚本额外）

| 参数 | 默认 | 说明 |
|------|------|------|
| `KINECT_SERIAL` | `000030413612` | 相机序列号 |
| `DEVICE_ID` | `-1` | `-1` 按序列号查找；`>=0` 用设备索引 |
| `CAMERA_FPS` | `30` | 彩色流帧率 5/15/30 |
| `USE_KALMAN` | `True` | 是否启用 2D 卡尔曼前馈 |
| `KALMAN_MANUAL_TIME` | `0.08` | 固定提前量（秒） |
| `DEPTH_MIN` / `DEPTH_MAX` | `0.1` / `5.0` | 有效深度范围（米） |
| `DEPTH_ROI_SHRINK` | `0.4` | bbox 内缩比例 |
| `DEPTH_PERCENTILE` | `10.0` | 深度分位数，越小越取前表面 |
| `XYZ_SMOOTH_ALPHA` | `0.3` | XYZ 低通平滑系数 |

> **注意**：COCO 80 类虽含 `mouse`，但在你的 Kinect 场景下精度有限。自训练流程见 **[YOLO_TRAIN.md](YOLO_TRAIN.md)**。

### 选型对比

| 维度 | ByteTrack | DeepSORT |
|------|-----------|----------|
| 速度 | 快，无 ReID | 较慢，需外观特征 |
| 遮挡 | 中等（低分框抢救） | 强（ReID 重识别） |
| 推荐场景 | 实时监控、多目标计数 | ID 稳定性要求高 |

---

## TRON2 双臂只读工具

逐际动力 **TRON2 EDU 双臂 + 二指夹爪** 的只读验证脚本。全程**不发送运动或夹爪控制指令**。  
完整说明见 **[TRON2.md](TRON2.md)**，问答日志见 **[TRON2_LOG.md](TRON2_LOG.md)**。

### 环境

```bash
conda activate locateanything   # limxsdk 已安装；ROBOT_TYPE 在 ~/.bashrc
cd /home/qingyan/eagle/Embodied
pip install -r requirements-tron2.txt
# limxsdk wheel：~/models/limx/limxsdk-lowlevel/python3/amd64/
```

连接机器人 WiFi 热点（如 `TRON2A_130_2.4G`）后 `ping 10.192.1.2` 验证。

### 运行

```bash
# 关节角（推荐 WebSocket）
bash scripts/robot/read_joints.sh

# 二指夹爪开合状态
bash scripts/robot/read_gripper.sh

# 底层 SDK 方式（备选）
bash scripts/robot/read_joints.sh sdk
bash scripts/robot/read_gripper.sh sdk
```

| 脚本 | 接口 | 说明 |
|------|------|------|
| `tron_read_joint_state_ws.py` | 上层 WebSocket `:5000` | 16 维关节角（左7+右7+头2） |
| `tron_read_joint_state.py` | `limxsdk` `subscribeRobotState` | 同上，退出用 `os._exit` 规避 segfault |
| `tron_read_gripper_state_ws.py` | WebSocket `request_get_limx_2fclaw_*` | 左右 `opening` 0–100 |
| `tron_read_gripper_state.py` | `subscribeGripperState` | 同上 |

环境变量：`ROBOT_IP`（默认 `10.192.1.2`）、`ACCID`（默认 `DACH_TRON2A_130`）。

### 夹爪控制测试（会真实运动）

```bash
# 先 dry-run 查看 JSON
python tool/tron_test_gripper_ws.py --action open --dry-run

# 张开 / 闭合 / 开合循环
bash scripts/robot/test_gripper.sh --action open --yes
bash scripts/robot/test_gripper.sh --action close --yes
bash scripts/robot/test_gripper.sh --action cycle --cycles 2 --hold 2 --yes

# 自定义左右开口度（0=闭合，100=最大张开）
bash scripts/robot/test_gripper.sh --left-opening 40 --right-opening 40 --yes
```

| 参数 | 默认 | 说明 |
|------|------|------|
| `--action` | — | `open` / `close` / `cycle` |
| `--opening` | open=80, cycle=60 | 预设动作开口度 |
| `--speed` / `--force` | 50 | 0–100 |
| `--hold` | 2.0 | cycle 每步间隔（秒） |
| `--yes` | 关 | 跳过交互确认 |
| `--dry-run` | 关 | 仅打印 JSON，不连机器人 |

**切勿运行**官方 `example_tron2*.py`（无限循环运动）。

### 真机 → RViz 仿真镜像

将真机当前姿态同步到 RViz（只读，不发运动指令）。需编译 `ros_ws` 并启动 `tron_rviz_sim.launch.py`，详见 **[TRON_SIM.md](TRON_SIM.md)**。

```bash
# 仅打印关节角与 TCP（无需 RViz）
bash scripts/robot/mirror_real_to_sim.sh --print-only

# 精确镜像（推荐）
bash scripts/robot/mirror_real_to_sim.sh --mode joints

# TCP 方式（经 IK，可能有偏差）
bash scripts/robot/mirror_real_to_sim.sh --mode tcp --duration 2
```

脚本自动 `conda activate locateanything` + `source ~/eagle/ros_ws/setup_eagle_ros.sh`，用 conda `python` 运行（勿直接用 `ros2 run`）。

### TRON2 手眼标定 Bringup

Kinect（pyk4a）+ ArUco + 只读 TCP，标定 `base_Link` ↔ `rgb_camera_link`。完整启动步骤、参数与分终端流程见 **[TRON_HANDEYE_BRINGUP.md](TRON_HANDEYE_BRINGUP.md)**。

```bash
# 终端 1
SENSOR_SN=你的序列号 bash scripts/calib/handeye_bringup.sh

# 终端 2
bash scripts/calib/handeye_calibrate.sh

# 标定完成后加载 TF
bash scripts/calib/handeye_apply_tf.sh
```

---

## 相关文档

- [TRON2.md](TRON2.md) — TRON2 集成指南（网络、SDK、URDF）
- [TRON2_LOG.md](TRON2_LOG.md) — TRON2 问答与问题解决日志
- [ARCHITECTURE.md](ARCHITECTURE.md) — 系统架构与数据流
- [SERVER_DEPLOY.md](SERVER_DEPLOY.md) — H100 远程服务部署与运维（含 SSH 隧道）
- [DEV_NOTES.md](DEV_NOTES.md) — 故障排查与日志说明
- [TRAINING.md](TRAINING.md) — 训练与微调
- [TRON_SIM.md](TRON_SIM.md) — RViz 仿真与真机镜像
- [BRINGUP.md](BRINGUP.md) — **全量脚本 Bringup 总指南**
- [TRON_HANDEYE_BRINGUP.md](TRON_HANDEYE_BRINGUP.md) — 手眼标定详细参数
- [../README.md](../README.md) — 官方 LocateAnything 说明
