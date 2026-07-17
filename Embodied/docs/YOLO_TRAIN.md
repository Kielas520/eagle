# YOLO 自定义数据集采集与训练指南

针对 Kinect 传送带 **鼠标（mouse）** 场景，用自训练 YOLO 替代 COCO 预训练权重，提升 `run/detect_kinect_live_yolo_3d.py` 的检测精度。

工作目录均为 `Embodied/`。

---

## 一、为什么需要自训练

| 问题 | COCO 预训练 `yolov8s.pt` | 自训练 |
|------|--------------------------|--------|
| 鼠标是小目标 | 720P 下易漏检 | 针对你的距离/角度优化 |
| 场景固定 | 背景、光照与实验室不同 | 用真实 Kinect 画面训练 |
| 传送带运动 | 未针对运动模糊优化 | 可录运动片段加入数据 |

---

## 二、整体流程

```
录制视频 → 抽帧 → 标注框 → 划分 train/val → 训练 → 部署 best.pt
tool/record_kinect.py   tool/export_video_frames.py   LabelImg/Roboflow   tool/train_yolo_mouse.sh
```

---

## 三、步骤 1：采集数据

### 3.1 录制 Kinect 视频

```bash
conda activate locateanything
cd ~/eagle/Embodied
python tool/record_kinect.py
```

建议录制 **多段、每段 30–60 秒**，覆盖：

- 0 只 / 1 只 / 2 只鼠标同时在传送带上
- 不同位置（左进、右进、中间）
- 不同速度、短暂遮挡
- 光照变化（开灯/关灯）
- 空传送带（负样本，防止误检）

输出示例：`examples/kinect_20250707_120000.mp4`

### 3.2 抽帧

```bash
python tool/export_video_frames.py \
  --video examples/kinect_20250707_120000.mp4 \
  --every 3 \
  --out datasets/mouse/raw_images
```

| 参数 | 建议 |
|------|------|
| `--every 3` | 30fps 视频约每秒 10 张，避免相邻帧过于重复 |
| `--max-frames 500` | 单视频上限，防止某一类场景过多 |

**数据量建议**（小目标检测）：

| 规模 | 图片数 | 说明 |
|------|--------|------|
| 最小可用 | 200–300 张 | 快速验证 |
| 推荐 | 800–1500 张 | 传送带稳定量产 |
| 较好 | 2000+ 张 | 多光照/多背景 |

---

## 四、步骤 2：标注

### 4.1 工具（任选）

| 工具 | 特点 |
|------|------|
| [Roboflow](https://roboflow.com) | 在线、自动划分、导出 YOLOv8 格式（推荐新手） |
| [LabelImg](https://github.com/HumanSignal/labelImg) | 本地、离线 |
| [CVAT](https://www.cvat.ai) | 团队协作 |

### 4.2 类别

只标一类即可：

```
0: mouse
```

### 4.3 标注规范

- 框 **紧贴鼠标边缘**，不要过大（深度 3D 依赖框中心）
- 被挡住超过一半可标可不标，但要前后一致
- **空场景**也保留图片（无 txt 或空 txt），降低误检
- 模糊帧可跳过

### 4.4 目录结构（YOLO 格式）

标注完成后整理为：

```
datasets/mouse/
├── data.yaml
├── images/
│   ├── train/          # 约 80% 图片
│   └── val/            # 约 20% 图片
└── labels/
    ├── train/          # 与 train 图片同名 .txt
    └── val/
```

每个 `labels/train/xxx.txt` 一行一个框（归一化坐标）：

```
0 0.512 0.445 0.083 0.062
# class_id  x_center  y_center  width  height   (0~1)
```

`data.yaml` 已提供模板：`datasets/mouse/data.yaml`（把 `path` 改成你的绝对路径）。

### 4.5 从 Roboflow 导出

1. 上传 `raw_images` 到 Roboflow 项目
2. 选择 **YOLOv8** 格式导出
3. 解压到 `datasets/mouse/`，确保与上述目录一致

---

## 五、步骤 3：训练

### 5.1 环境

```bash
conda activate locateanything
pip install -r requirements-yolo-track.txt
```

### 5.2 一键训练

```bash
cd ~/eagle/Embodied
bash scripts/train/train_yolo_mouse.sh
```

可选环境变量：

```bash
MODEL=yolov8s.pt EPOCHS=120 IMGSZ=1280 BATCH=4 bash scripts/train/train_yolo_mouse.sh
```

| 参数 | 建议 | 说明 |
|------|------|------|
| `MODEL` | `yolov8s.pt` | 小目标比 n 好；显存够可试 `yolov8m.pt` |
| `IMGSZ` | `1280` | 与 Kinect 720P 宽度一致 |
| `EPOCHS` | `100–200` | 有 early stopping（patience=20） |
| `BATCH` | `4–16` | 显存不足则减小 |

### 5.3 手动训练命令

```bash
yolo detect train \
  data=datasets/mouse/data.yaml \
  model=yolov8s.pt \
  imgsz=1280 \
  epochs=100 \
  batch=8 \
  device=0 \
  project=runs/mouse \
  name=yolov8s_mouse
```

### 5.4 查看结果

训练输出：`runs/mouse/yolov8s_mouse/`

- `weights/best.pt` — 验证集最优，**部署用这个**
- `weights/last.pt` — 最后一轮
- `results.png` — loss、mAP 曲线

---

## 六、步骤 4：验证与部署

### 6.1 离线验证

```bash
yolo detect predict \
  model=runs/mouse/yolov8s_mouse/weights/best.pt \
  source=examples/kinect_xxx.mp4 \
  imgsz=1280 \
  conf=0.15 \
  save=True
```

### 6.2 部署到实时脚本

```bash
cp runs/mouse/yolov8s_mouse/weights/best.pt /home/qingyan/models/yolo/mouse_best.pt
```

修改 `run/detect_kinect_live_yolo_3d.py`：

```python
YOLO_MODEL = "/home/qingyan/models/yolo/mouse_best.pt"
TARGET_CLASSES = "mouse"   # 与 data.yaml 中 names 一致
YOLO_CONF = 0.20         # 根据验证集调
```

```bash
python run/detect_kinect_live_yolo_3d.py --ros
```

---

## 七、采集与训练技巧（传送带场景）

1. **负样本**：录几段空传送带，减少把皮带/污渍当成鼠标
2. **双鼠同框**：多录两只同时出现的片段，提升多目标 recall
3. **进出场**：鼠刚进/刚出画面时多采一些，改善边缘漏检
4. **不要只标清晰帧**：略模糊的运动帧也要标，否则运行时仍漏
5. **train/val 按视频分**：同一 MP4 的帧不要既在 train 又在 val，防止“背答案”
6. **迭代**：先训 100 epoch → 部署看漏检/误检 → 补采困难样本 → 再训

---

## 八、常见问题

| 现象 | 处理 |
|------|------|
| mAP 很低 | 增加数据量；检查标注是否漏标；提高 `IMGSZ` |
| 训练显存不足 | 减小 `BATCH` 或换 `yolov8n.pt` 再微调 |
| 实时仍漏检 | 降低 `YOLO_CONF`；确认 `YOLO_IMGSZ=1280` |
| 误检多 | 加空场景负样本；提高 `YOLO_CONF` |
| 框抖动 | 跟踪器参数见 `run/detect_kinect_live_yolo_3d.py` 顶部注释 |

---

## 九、相关文件

| 文件 | 用途 |
|------|------|
| `tool/record_kinect.py` | Kinect 录 MP4 |
| `tool/export_video_frames.py` | MP4 抽帧 |
| `datasets/mouse/data.yaml` | 数据集配置 |
| `tool/train_yolo_mouse.sh` | 训练脚本 |
| `run/detect_kinect_live_yolo_3d.py` | 实时 3D + ROS |
