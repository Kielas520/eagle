# Eagle 项目中文总览

<div align="center">

**NVIDIA Eagle 视觉-语言模型家族 · 本地部署与具身智能应用**

[![Code License](https://img.shields.io/badge/代码许可-Apache_2.0-green.svg)](LICENSE)
[![Model License](https://img.shields.io/badge/模型许可-NVIDIA-red.svg)](Eagle2_5/LICENSE_MODEL)

[English README](README.md) · [上游仓库](https://github.com/NVlabs/Eagle) · [模型集合](https://huggingface.co/collections/nvidia/eagle)

</div>

---

## 项目简介

本仓库基于 [NVIDIA Eagle](https://github.com/NVlabs/Eagle) 上游项目，整合了 Eagle 视觉-语言模型（VLM）家族的完整代码，并在此基础上扩展了 **LocateAnything 具身智能落地能力**——包括 Kinect 实时检测、离线视频处理、远程 VLM 服务部署等脚本与文档。

**Eagle** 是 NVIDIA 提出的前沿视觉-语言模型系列，覆盖通用多模态理解、长上下文推理与具身智能等方向，已被应用于 GR00T、Nemotron、Cosmos 等多个旗舰项目。

| 子项目 | 目录 | 定位 |
|--------|------|------|
| **Eagle** | [`Eagle/`](Eagle/) | 第一代 VLM，混合视觉编码器（Mixture of Encoders） |
| **Eagle 2.5** | [`Eagle2_5/`](Eagle2_5/) | 长上下文 VLM，支持 512 帧视频与 4K 图像理解 |
| **LocateAnything** | [`Embodied/`](Embodied/) | 通用视觉-语言定位模型，支持检测、指向、GUI 定位等 |
| **本仓库扩展** | [`Embodied/shell/`](Embodied/shell/) · [`Embodied/document/`](Embodied/document/) | Kinect 推理、服务部署、中文运维文档 |

---

## 仓库结构

```
eagle/
├── README.md              # 上游英文总览
├── README_cn.md           # 本文件：中文总览
├── LICENSE                # Apache 2.0 代码许可
│
├── Eagle/                 # Eagle 第一代（ICLR 2025 Spotlight）
│   ├── eagle/             # 模型、训练、推理代码
│   ├── scripts/           # 训练脚本
│   ├── gradio_demo.py     # Gradio 演示
│   └── README.md
│
├── Eagle2_5/              # Eagle 2.5（NeurIPS 2025）
│   ├── eaglevl/           # 模型与训练框架
│   ├── document/          # 安装、数据、训练、推理文档
│   ├── streamlit_demo/    # Streamlit 交互演示
│   ├── deployment/        # TensorRT-LLM 部署
│   └── shell/             # 训练与推理脚本
│
└── Embodied/              # LocateAnything（ECCV 2026）
    ├── eaglevl/           # 模型实现
    ├── evaluation/        # 评测工具
    ├── run/               # ★ 实时检测入口
    ├── tool/              # ★ 辅助工具与 HTTP 服务
    ├── lib/               # ★ 共享库（Worker、Kinect、YOLO 等）
    ├── shell/             # ★ 部署与服务脚本（本仓库扩展）
    ├── document/          # ★ 中文技术文档（本仓库扩展）
    └── README.md
```

> **说明**：上游 PDF、图片等资源文件体积较大，本仓库通过 [`.gitignore`](.gitignore) 排除了 LFS 占位文件。需要完整资源时请从 [HuggingFace](https://huggingface.co/collections/nvidia/eagle) 或 [上游 GitHub](https://github.com/NVlabs/Eagle) 获取。

---

## 模型家族一览

| 模型 | 特点 | 代表权重 | 文档入口 |
|------|------|----------|----------|
| **LocateAnything** | 并行框解码（PBD），通用定位与检测 | [LocateAnything-3B](https://huggingface.co/nvidia/LocateAnything-3B) | [Embodied/README.md](Embodied/README.md) |
| **Eagle 2.5** | 长视频/高分辨率图像，最长 128K 上下文 | [Eagle2.5-8B](https://huggingface.co/nvidia/Eagle2.5-8B) | [Eagle2_5/document/0.onboarding.md](Eagle2_5/document/0.onboarding.md) |
| **Eagle 2** | 前沿图像理解，数据策略探索 | [Eagle2-9B](https://huggingface.co/nvidia/Eagle2-9B) | [Eagle/README.md](Eagle/README.md) |
| **Eagle** | 混合视觉编码器，高分辨率 OCR/文档 | [Eagle-X5-13B-Chat](https://huggingface.co/NVEagle/Eagle-X5-13B-Chat) | [Eagle/README.md](Eagle/README.md) |

完整模型列表见 [README.md#Model-Zoo](README.md#model-zoo)。

---

## 快速开始

根据你的目标选择对应入口：

### 1. LocateAnything 本地推理（推荐）

适用于目标检测、视觉定位、Kinect 实时预览等具身智能场景。

```bash
# 克隆仓库
git clone http://175.178.46.12:8011/embodied_developer/eagle.git
cd eagle/Embodied

# 创建环境（Python 3.10，PyTorch 2.6+cu124）
conda create -n locateanything python=3.10 -y
conda activate locateanything
pip install -e .

# 下载模型（需 HuggingFace 访问权限）
# 将 LocateAnything-3B 放到本地，例如 /path/to/models/LocateAnything-3B

# 单图检测验证
python tool/detect_by_text.py \
  --image /path/to/image.jpg \
  --text "鼠标" \
  --mode phrase \
  --output result.jpg
```

详细参数与 Kinect 工作流见 **[Embodied/document/BRINGUP.md](Embodied/document/BRINGUP.md)**（全量启动）· **[SCRIPTS.md](Embodied/document/SCRIPTS.md)**（参数详解）。

### 2. Kinect 录制 → 离线检测（推荐成片）

```bash
cd Embodied
conda activate locateanything

# 步骤 1：录制 Kinect 彩色流
python tool/record_kinect.py          # 输出 examples/kinect_YYYYMMDD_HHMMSS.mp4

# 步骤 2：离线逐帧/隔帧检测
python tool/detect_video.py \
  --video examples/kinect_20250630_120000.mp4 \
  --text "鼠标" \
  --mode phrase \
  --infer-every 3
```

### 3. Kinect 实时预览（VLM + 追踪 + 卡尔曼前馈）

```bash
cd Embodied
conda activate locateanything
python run/detect_kinect_live.py     # 参数在文件顶部配置区修改
```

实时链路架构：

```
Kinect 取流 → LocateAnything VLM (~300ms)
           → OSTrack 追踪 (~7ms/帧)
           → 卡尔曼前馈（可选，仅影响预览）
           → tkinter 预览窗口
```

详见 **[Embodied/document/ARCHITECTURE.md](Embodied/document/ARCHITECTURE.md)**。

### 3b. Kinect 实时预览（YOLO + ByteTrack/DeepSORT，备选）

不依赖 VLM，适合 COCO 已知类别或自训练 YOLO 权重的多目标跟踪：

```bash
cd Embodied
conda activate locateanything
pip install -r requirements-yolo-track.txt   # 首次

python run/detect_kinect_live_yolo.py              # 2D
python run/detect_kinect_live_yolo_3d.py --ros     # 3D + ROS
```

YOLO 权重推荐放在 `/home/bbncf305/models/yolo/`（与 LocateAnything 同级），在脚本顶部修改 `YOLO_MODEL`。详见 **[Embodied/document/SCRIPTS.md](Embodied/document/SCRIPTS.md)** 的 YOLO 管线章节。

### 4. 远程 VLM 服务部署（边缘 + 云端）

本机 GPU 留给 OSTrack 追踪，VLM 推理部署在 H100 服务器：

```bash
# 服务器端（H100）
cd ~/eagle/Embodied
bash shell/deploy_locateanything_server.sh    # 首次部署
bash shell/start_locateanything_server.sh     # 启动服务（端口 8765）

# 本机端（3090 + Kinect）
# 建立 SSH 隧道后，run/detect_kinect_live.py 通过 HTTP 调用远程 VLM
ssh -p 42150 -L 8765:127.0.0.1:8765 user@server -N
```

完整运维手册见 **[Embodied/document/SERVER_DEPLOY.md](Embodied/document/SERVER_DEPLOY.md)**。

### 5. Eagle 2.5 训练与推理

```bash
cd Eagle2_5
# 按顺序阅读文档：
# 1. document/1.installing.md      — 环境安装
# 2. document/2.preparing_playground.md — 数据准备
# 3. document/3.training.md        — 训练
# 4. document/4.streamlit_demo.md  — 演示
# 5. document/5.inference.md       — 推理
```

### 6. Eagle 第一代训练与演示

```bash
cd Eagle
pip install -e .
# 训练：train.py / train_mem.py
# 演示：gradio_demo.py
# 评测：evaluate_lmms_eval.py
```

---

## 本仓库扩展功能

在 upstream Eagle 基础上，本仓库重点扩展了 **Embodied/LocateAnything 的工程化落地**：

### 应用脚本

| 脚本 | 用途 |
|------|------|
| `tool/detect_by_text.py` | 单张图片 + 文字查询 → 检测框 |
| `tool/detect_video.py` | MP4 离线逐帧/隔帧检测 → 带框视频 |
| `tool/record_kinect.py` | Azure Kinect DK 彩色流录制 |
| `run/detect_kinect_live.py` | Kinect 实时取流 + VLM + OSTrack + 预览 |
| `tool/locateanything_server.py` | HTTP API 服务，供远程客户端调用 |
| `lib/locateanything_worker.py` | Worker 封装，支持单帧与 batch 推理 |
| `tool/read_joints.sh` | TRON2 双臂只读关节角（WebSocket / SDK） |
| `tool/read_gripper.sh` | TRON2 二指夹爪只读状态 |

### TRON2 双臂（逐际动力）

感知在 Eagle（Kinect + YOLO/VLM），机器人在 TRON2。当前仅提供**只读**连接验证脚本；控制层与手眼标定待建。  
SDK / URDF 放在 `~/models/limx/`，业务脚本在 `Embodied/tool/`。

```bash
conda activate locateanything
cd ~/eagle/Embodied
bash tool/read_joints.sh
bash tool/read_gripper.sh
```

详见 **[Embodied/document/TRON2.md](Embodied/document/TRON2.md)** 与问答日志 **[TRON2_LOG.md](Embodied/document/TRON2_LOG.md)**。

### 部署脚本（`Embodied/shell/`）

| 脚本 | 用途 |
|------|------|
| `deploy_locateanything_server.sh` | H100 服务器首次部署（conda 环境 + 依赖） |
| `start_locateanything_server.sh` | 一键启动 VLM 服务 |
| `stop_locateanything_server.sh` | 停止 VLM 服务 |
| `locate-anything-lora-visual-prompt.sh` | LoRA 视觉提示微调 |
| `locate-anything-streaming.sh` | 流式推理 |

### 中文技术文档（`Embodied/document/`）

| 文档 | 内容 |
|------|------|
| [BRINGUP.md](Embodied/document/BRINGUP.md) | **全量脚本 Bringup 总指南**（VLM / YOLO / ROS / TRON2 / 手眼） |
| [SCRIPTS.md](Embodied/document/SCRIPTS.md) | 脚本参数详解、性能参考 |
| [ARCHITECTURE.md](Embodied/document/ARCHITECTURE.md) | 系统架构与数据流 |
| [SERVER_DEPLOY.md](Embodied/document/SERVER_DEPLOY.md) | H100 远程服务部署与运维 |
| [DEV_NOTES.md](Embodied/document/DEV_NOTES.md) | 开发笔记与故障排查 |
| [TRAINING.md](Embodied/document/TRAINING.md) | 训练与微调 |
| [DATA_PREPARATION.md](Embodied/document/DATA_PREPARATION.md) | 数据准备 |
| [RESULTS.md](Embodied/document/RESULTS.md) | 评测结果 |
| [TRON2.md](Embodied/document/TRON2.md) | TRON2 双臂集成指南（网络、SDK、URDF） |
| [TRON2_LOG.md](Embodied/document/TRON2_LOG.md) | TRON2 问答与问题解决日志 |

---

## 环境要求

### LocateAnything 本地推理（Embodied）

| 依赖 | 版本/说明 |
|------|-----------|
| Python | 3.10 |
| PyTorch | 2.6 + CUDA 12.4 |
| flash-attn | 2.7.4.post1（源码编译） |
| 模型 | [LocateAnything-3B](https://huggingface.co/nvidia/LocateAnything-3B) |
| GPU | RTX 3090 24GB 及以上（VLM + OSTrack 约 8–10 GB 显存） |
| Kinect（可选） | Azure Kinect DK，USB 3.0 + 电源 |
| OSTrack（可选） | 实时追踪，配置于 `locateanything` conda 环境 |

### Eagle 2.5 训练

| 依赖 | 说明 |
|------|------|
| GPU | 建议多卡 A100/H100 |
| 上下文长度 | 单卡可支持 32K（8B 模型） |
| 详见 | [Eagle2_5/document/1.installing.md](Eagle2_5/document/1.installing.md) |

---

## 推荐工作流

```
                    ┌─────────────────────────────────────┐
                    │         选择使用场景                 │
                    └──────────────┬──────────────────────┘
                                   │
          ┌────────────────────────┼────────────────────────┐
          ▼                        ▼                        ▼
   单图/视频验证            Kinect 离线成片           Kinect 实时预览
 tool/detect_by_text.py    tool/record → tool/detect_video.py    run/detect_kinect_live.py
          │                        │                        │
          └────────────────────────┼────────────────────────┘
                                   │
                    ┌──────────────┴──────────────┐
                    │  本机 GPU 不足？             │
                    └──────────────┬──────────────┘
                          是       │       否
                          ▼        │        ▼
              locateanything_server   本地 VLM 推理
              + SSH 隧道远程调用
```

---

## 性能参考（RTX 3090）

| 场景 | 配置 | 耗时 |
|------|------|------|
| VLM 推理 | `INFER_SCALE=0.6` | ~287–324 ms/次 |
| VLM 推理 | `INFER_SCALE=1.0` | ~1059 ms/次 |
| OSTrack 追踪 | 单目标稳态 | ~7 ms/帧 |
| 卡尔曼前馈 | 纯 CPU | < 1 ms/帧 |

LocateAnything 在单张 H100 上可达 **12.7 BPS**（Boxes Per Second），约为 Qwen3-VL 的 10 倍、Rex-Omni 的 2.5 倍。

---

## 文档导航

### 按子项目

| 子项目 | 入门文档 | 进阶文档 |
|--------|----------|----------|
| LocateAnything | [Embodied/README.md](Embodied/README.md) | [SCRIPTS.md](Embodied/document/SCRIPTS.md) · [ARCHITECTURE.md](Embodied/document/ARCHITECTURE.md) |
| Eagle 2.5 | [Eagle2_5/document/0.onboarding.md](Eagle2_5/document/0.onboarding.md) | [训练](Eagle2_5/document/3.training.md) · [推理](Eagle2_5/document/5.inference.md) |
| Eagle | [Eagle/README.md](Eagle/README.md) | 训练/评测见 Eagle 目录内 README |

### 按任务

| 我想… | 去看… |
|--------|-------|
| 跑通单图检测 | [SCRIPTS.md § detect_by_text](Embodied/document/SCRIPTS.md) |
| Kinect 录制成片 | [SCRIPTS.md § record + detect_video](Embodied/document/SCRIPTS.md) |
| 实时预览跟框 | [SCRIPTS.md § detect_kinect_live](Embodied/document/SCRIPTS.md) |
| 部署远程 VLM 服务 | [SERVER_DEPLOY.md](Embodied/document/SERVER_DEPLOY.md) |
| ROS2 部署与 RViz（Ubuntu 22.04 + Humble） | [ROS_DEPLOY.md](Embodied/document/ROS_DEPLOY.md) |
| 环境检查 | `bash ~/eagle/ros_ws/scripts/check_env.sh` |
| 了解系统架构 | [ARCHITECTURE.md](Embodied/document/ARCHITECTURE.md) |
| TRON2 双臂只读连接 | [TRON2.md](Embodied/document/TRON2.md) · [TRON2_LOG.md](Embodied/document/TRON2_LOG.md) |
| 排查报错 | [DEV_NOTES.md](Embodied/document/DEV_NOTES.md) |
| 微调 LocateAnything | [TRAINING.md](Embodied/document/TRAINING.md) |
| 训练 Eagle 2.5 | [Eagle2_5/document/3.training.md](Eagle2_5/document/3.training.md) |

---

## 更新日志

| 时间 | 内容 |
|------|------|
| 2026/07 | 本仓库：整合 Eagle 全家桶代码，新增 Kinect 推理脚本与中文部署文档 |
| 2026/06 | LocateAnything 被 ECCV 2026 接收；支持 LoRA 视觉提示微调 |
| 2025/10 | Eagle 2.5 源码发布（NeurIPS 2025） |
| 2025/01 | Eagle 2 技术报告与模型发布 |
| 2024/08 | Eagle 第一代发布（ICLR 2025 Spotlight） |

完整上游更新见 [README.md#Updates](README.md#updates)。

---

## 引用

如在学术研究中使用本项目，请引用对应论文（BibTeX 见 [README.md#Citation](README.md#citation)）：

- **LocateAnything** — ECCV 2026
- **LocateAnything3D** — CVPR 2026
- **Eagle 2.5** — NeurIPS 2025
- **Eagle 2** — arXiv 2025
- **Eagle** — ICLR 2025 Spotlight

---

## 许可证

| 内容 | 许可 |
|------|------|
| 代码 | [Apache 2.0](LICENSE) |
| 预训练模型权重 | [NVIDIA License](Eagle2_5/LICENSE_MODEL) 或 CC BY-NC 4.0 |
| 贡献指南 | [CONTRIBUTING.md](CONTRIBUTING.md) |

模型权重仅供非商业研究预览使用。使用前请确保符合所有适用法律法规。

---

## 致谢

- 上游项目：[NVlabs/Eagle](https://github.com/NVlabs/Eagle)
- 模型与 Demo：[HuggingFace nvidia/eagle](https://huggingface.co/collections/nvidia/eagle)
- 基础框架：LLaVA、InternVL、LMMs-Eval 等开源项目
