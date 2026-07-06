# 开发故障与日志记录

Kinect + LocateAnything 本地部署过程中遇到的问题、日志含义与修复记录。  
环境：Ubuntu（GLIBC 2.31）、RTX 3090 24GB、conda `locateanything`、Kinect 序列号 `000030413612`。

相关文档：[SCRIPTS.md](SCRIPTS.md)（启动方式）· [ARCHITECTURE.md](ARCHITECTURE.md)（架构与数据流）

---

## 日志字段说明

### detect_kinect_live.py / detect_video.py — VLM 推理

```
[infer 3] frame 6: 1 box(es), 0 point(s), 312 ms
```

| 字段 | 含义 |
|------|------|
| `infer 3` | 第 3 次 VLM 推理（非视频帧序号） |
| `frame 6` | 当前视频/相机帧索引 |
| `312 ms` | 外层 `infer_boxes()` wall-clock 耗时 |

### detect_kinect_live.py — 预览状态栏

```
cap 29.8 fps | infer 3.2 fps | boxes 1 (OSTrack+KF183ms)
q: quit  i: infer now
```

| 字段 | 含义 |
|------|------|
| `cap` | Kinect 取流帧率 |
| `infer` | VLM 推理频率（1000 / 单次推理 ms） |
| `boxes N` | 当前显示框数量 |
| `OSTrack` / `CSRT` | 中间帧追踪器 |
| `KF183ms` | 卡尔曼 hybrid 前馈提前量（manual + 帧间隔） |
| `reuse` | `TRACKER=none`，中间帧复用 VLM 框 |

### detect_kinect_live.py — OSTrack 加载

```
Loading OSTrack: config=vitb_256_mae_ce_32x4_ep300, checkpoint=.../pytorch_model.bin, device=cuda
test config: {...}
```

首帧 VLM 出框后懒加载；首帧 init ~190ms，之后 `[infer N]` 与追踪并行。

### detect_kinect_live.py — 启动摘要

```
Kinect opened: serial=000030413612, query='mouse', camera=30 fps, mode=phrase,
infer every 3 frame(s), tracker=ostrack
Model loaded in 3.5s
```

### 模型内部 Statistic Info（`VERBOSE_MODEL=True`）

```
Statistic Info: generate_time=0.29s, ...
```

- `generate_time` 与外层 `[infer N] ... ms` 一致，表示 VLM 生成阶段
- 若出现 `flash_attn is not available, falling back to sdpa`，说明未装或未加载 flash-attn（见下文）

### Kinect 启动

```
  device 0: serial=000030413612
Kinect opened: serial=000030413612, fps=30
```

- 多设备时会逐个打印 serial，按 `KINECT_SERIAL` 匹配
- `No Azure Kinect device found` → USB/电源/驱动问题

---

## 已解决问题

### 1. 中文标签显示 `???`

**现象**：检测框标签中文乱码。

**原因**：OpenCV 默认字体不支持 CJK。

**修复**：改用 PIL + Noto CJK 字体绘制标签（`detect_kinect_live.py` / `detect_video.py`）。

---

### 2. PIL `draw.rectangle` 崩溃退出

**现象**：偶发进程直接退出，无 Python traceback。

**原因**：模型返回无效框坐标（如 `x1 > x2`）。

**修复**：`sanitize_box()` 在绘制前裁剪/交换坐标。

---

### 3. OpenCV + Qt + CUDA 段错误

**现象**：启动预览或 `cv2.imshow` 时段错误。

**原因**：`opencv-python` 带 Qt 后端与 CUDA/tkinter 冲突。

**修复**：
- 安装 `opencv-python-headless`
- 实时预览改用 **tkinter**（`detect_kinect_live.py`、`record_kinect.py`）

---

### 4. flash-attn 预编译 wheel GLIBC 不兼容

**现象**：

```
ImportError: ... GLIBC_2.32 not found (required by ...flash_attn...)
```

**原因**：系统 GLIBC 2.31，预编译 wheel 针对更新系统构建。

**处理**：卸载 wheel，改 **源码编译**（方案 A，已成功）。

---

### 5. flash-attn 源码编译：链接 `-lcudart` 失败

**现象**：85/85 nvcc 单元编译成功，链接报：

```
compiler_compat/ld: cannot find -lcudart
```

**原因**：conda 的 `compiler_compat/ld` 默认不搜索 `$CONDA_PREFIX/lib`。

**修复**：编译前设置：

```bash
conda activate locateanything
export CUDA_HOME=$CONDA_PREFIX
export PATH=$CUDA_HOME/bin:$PATH
export CPATH=$CONDA_PREFIX/targets/x86_64-linux/include
export CPLUS_INCLUDE_PATH=$CONDA_PREFIX/targets/x86_64-linux/include
export LIBRARY_PATH=$CONDA_PREFIX/lib:$CONDA_PREFIX/targets/x86_64-linux/lib
export LDFLAGS="-L$CONDA_PREFIX/lib -L$CONDA_PREFIX/targets/x86_64-linux/lib"
export FLASH_ATTN_CUDA_ARCHS="80"   # RTX 3090，仅 Ampere 可缩短编译
export MAX_JOBS=4
pip install /tmp/flash_attn-2.7.4.post1.tar.gz --no-build-isolation --no-cache-dir
```

**验证**：

```bash
python -c "import flash_attn; print(flash_attn.__version__)"
# 2.7.4.post1
```

conda 需已安装：`cuda-nvcc=12.4`、`cuda-cccl`、`cuda-cudart-dev`。

---

### flash-attn 安装后报 `NotImplementedError: flash_attention_2`

**现象**（RTX 3090 / 非 Hopper）：

```
magi_attention not available, falling back to flash_attention_2
...
NotImplementedError: self._attn_implementation='flash_attention_2'
```

**原因**：
- 模型 `config.json` 默认 `_attn_implementation: magi`
- 无 magi 时 decoder **层**回退到 `flash_attention_2`
- 但 `Qwen2Model.forward` 的 MTP 自定义 mask **只支持** `magi` / `sdpa`
- 二者不一致导致崩溃

**修复**（已在 `locateanything_worker.py`）：
- 加载前将 `config.text_config._attn_implementation` 强制设为 `sdpa`
- 若层仍为 `Qwen2FlashAttention2`，运行时切换为 `Qwen2SdpaAttention`
- MoonViT 视觉端仍可用 flash-attn，与文本 decoder 独立

**说明**：非 Hopper GPU 上标准推理路径应用 **sdpa**，不是 `flash_attention_2`；`la_flash` 批量模式见 `use_batch_runtime=True`。

---

### 6. flash-attn GitHub pip 安装失败（无 nvcc）

**现象**：`pip install flash-attn` 报找不到 CUDA / nvcc。

**处理**：在 conda 内安装 `cuda-nvcc`，或改用源码包 + 环境变量（见上文 §5）。

---

## 已知限制（非 Bug）

### 实时检测：VLM 仍是瓶颈

- VLM 单帧 ~300ms（`INFER_SCALE=0.6`），无法靠追踪/卡尔曼缩短
- **OSTrack** 解决 VLM 间隔内框冻结（每帧 ~7ms 更新）
- **卡尔曼** 解决显示层延迟感（打提前量，仅改预览框）
- 离线成片仍推荐 `record_kinect.py` → `detect_video.py`

### 追踪 + 卡尔曼分工

| 层 | 模块 | 作用 |
|----|------|------|
| 语义检测 | VLM | 认目标、周期性校正 |
| 中间帧跟框 | OSTrack / CSRT | 每帧更新 bbox |
| 显示前馈 | `bbox_kalman.py` | 观测 + 速度 × 提前量，仅影响 tkinter |

### 多目标与 ID

- VLM 出 N 框 → N 个 OSTrack session，各自独立追踪
- 界面 **不显示 track id**，所有框标签均为 `TEXT`
- VLM `reset()` 时 session 重建，框顺序可能对调（无 IoU id 延续）

### 卡尔曼前馈注意

- 前 **5 帧**（`DETECTING_THRESHOLD`）只做平滑，不前馈
- `KALMAN_MANUAL_TIME` 过大 → 框冲过头；过小 → 仍有滞后感
- 快速变向时匀速模型可能 overshoot

### la_flash 与实时单帧

- `la_flash` 是模型目录内的批量推理加速后端（`batch_utils/` + `kernel_utils/`）
- `detect_kinect_live.py` 默认 `use_batch_runtime=False`，**单帧路径收益有限**
- 批量离线推理或 `LocateAnythingWorker(use_batch_runtime=True)` 收益更大

启用检查：

```bash
export PYTHONPATH=/home/bbncf305/models/LocateAnything-3B:$PYTHONPATH
python -c "from kernel_utils import is_available; print(is_available())"
# True
```

---

## 常见问题排查

### Kinect 找不到设备

| 检查项 | 命令/操作 |
|--------|-----------|
| USB 3.0 | 插蓝色口，避免 Hub |
| 电源 | 官方电源适配器 |
| 库路径 | `kinect_utils.py` 自动追加 `/usr/lib/x86_64-linux-gnu/libk4a1.4` |
| 设备列表 | `python -c "from pyk4a import connected_device_count; print(connected_device_count())"` |

### 模型加载 OOM

- RTX 3090 24GB 跑 3B bf16 通常足够
- 关闭其他占 GPU 进程：`nvidia-smi`
- 降低 `INFER_SCALE` 减少视觉 token

### ffmpeg 未找到

**现象**：`Warning: ffmpeg not found, using OpenCV codec`

**影响**：部分播放器无法播放输出 MP4。

**处理**：`sudo apt install ffmpeg`

### batch_utils 导入失败

**现象**：

```
ImportError: Batch inference requires ... batch_utils/ and kernel_utils/ on PYTHONPATH
```

**处理**：

```bash
export PYTHONPATH=/home/bbncf305/models/LocateAnything-3B:$PYTHONPATH
```

### OSTrack 加载失败

| 现象 | 处理 |
|------|------|
| `OSTrack repo not found` | 确认 `~/OSTrack` 存在，`conda activate locateanything` |
| `checkpoint not found` | 检查 `OSTRACK_CHECKPOINT` 或 ModelScope 权重路径 |
| `No module named 'torch._six'` | 已补丁 `OSTrack/lib/train/data/loader.py` |
| `No module named 'visdom'` | 已补丁 `OSTrack/lib/vis/visdom_cus.py` stub |
| `unexpected keyword argument 'device'` | 已补丁 `OSTrack/lib/test/tracker/ostrack.py` |

### 推理极慢（>1s/帧）

- 检查 `INFER_SCALE` 是否为 1.0
- 检查日志是否仍在 `falling back to sdpa`
- 首次推理含 CUDA warmup，以第 2 次 `[infer]` 为准

---

## 环境快照（2026-07）

| 组件 | 版本/路径 |
|------|-----------|
| Python | 3.10（conda locateanything） |
| PyTorch | 2.6.0+cu124 |
| flash-attn | 2.7.4.post1（源码编译） |
| 模型 | `/home/bbncf305/models/LocateAnything-3B` |
| Kinect SDK | libk4a 1.4 |
| GPU | RTX 3090 24GB |
| OSTrack | `/home/bbncf305/OSTrack` + ModelScope 权重 |
| 实时默认 | `TRACKER=ostrack`，`USE_KALMAN=True` |

---

## OSTrack 环境

**路径**：
- 仓库：`/home/bbncf305/OSTrack`
- 权重：`.../damo/cv_vitb_video-single-object-tracking_ostrack/pytorch_model.bin`
- 适配：`/home/bbncf305/Magpie/src/tracking_pkg/tracking_pkg/core/`

**conda 环境变量**（`conda activate locateanything` 自动生效）：
- `OSTRACK_PATH`
- `OSTRACK_CHECKPOINT`
- `MAGPIE_TRACKING_PKG`

**额外 pip**：`easydict tensorboardX tensorboard pyyaml thop jpeg4py lmdb modelscope`

**本地补丁**（兼容 PyTorch 2.6 / 无 visdom）：
- `OSTrack/lib/train/data/loader.py`
- `OSTrack/lib/vis/visdom_cus.py`
- `OSTrack/lib/test/tracker/ostrack.py`

**验证命令**：
```bash
conda activate locateanything
cd ~/eagle/Embodied
python -c "from ostrack_tracker_manager import OSTrackTrackerManager; OSTrackTrackerManager(lazy_load=False); print('OK')"
```

---

## 2D 卡尔曼前馈（bbox_kalman.py）

参考 Magpie `Kalman3D` 思路，适配 2D 像素空间。

**状态**：`[cx, cy, w, h, vx, vy, vw, vh]` 恒定速度模型。

**前馈公式**（预热 5 帧后）：

```
display_box = last_observation + velocity × lead_time
lead_time = manual_time + frame_interval   # hybrid 模式
```

**配置**（`detect_kinect_live.py` 顶部）：

| 变量 | 默认 | 说明 |
|------|------|------|
| `USE_KALMAN` | `True` | 开关 |
| `KALMAN_PREDICT_MODE` | `hybrid` | 见 Magpie 同名模式 |
| `KALMAN_MANUAL_TIME` | `0.12` | 固定提前量（秒） |
| `KALMAN_MAX_JUMP_PX` | `120` | VLM 跳变重建阈值 |

**调参**：

- `TRACKER=ostrack` → `manual_time` 0.05–0.12
- `TRACKER=none` → `manual_time` 0.25–0.35

**验证**：

```bash
cd ~/eagle/Embodied
python -c "from bbox_kalman import BBoxKalmanManager; print('OK')"
```

**与 Magpie Kalman6D 区别**：Magpie 做 3D 位姿 + 机械臂延迟；本模块仅 2D 预览，无 ROS / 深度依赖。

---

## 变更记录

| 日期 | 内容 |
|------|------|
| 2026-06 | Kinect 实时脚本：tkinter 显示、sanitize_box、顶部配置区 |
| 2026-06 | 新增 `record_kinect.py` Kinect 录制 |
| 2026-06 | flash-attn 方案 A 源码编译成功（LIBRARY_PATH 修复链接） |
| 2026-06 | la_flash / batch_utils 验证；locateanything_worker 强制 sdpa |
| 2026-07 | OSTrack 环境 + `ostrack_tracker_manager.py`；`TRACKER=ostrack` |
| 2026-07 | `bbox_kalman.py` 2D 前馈；`USE_KALMAN` 接入实时预览 |
| 2026-07 | 新增 [ARCHITECTURE.md](ARCHITECTURE.md) 系统架构与数据流文档 |

---

## 待观察 / 未解决

- [ ] conda 环境迁移后需重装 flash-attn（保存编译好的 wheel 可加速）
- [ ] OSTrack 快速遮挡后 session 丢失，需等 VLM 下次校正
- [ ] 多目标 VLM reset 时无跨帧 track id（仅 IoU 匹配卡尔曼）
- [ ] 卡尔曼快速变向可能 overshoot，需按场景调 `KALMAN_MANUAL_TIME`
- [ ] 多 Kinect 同时接入时的 device_id 选择逻辑需手动确认 serial
