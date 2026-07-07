# LocateAnything H100 远程服务部署与运维

在 GPU 服务器（H100-02）上部署 `tool/locateanything_server.py`，本机 Kinect 通过 HTTP 调用 VLM，本机 GPU 留给 OSTrack。

相关：[SCRIPTS.md](SCRIPTS.md) · [ARCHITECTURE.md](ARCHITECTURE.md)

---

## 1. 架构与分工

```
本机 (3090)                              H100 服务器 (111.4.242.8)
─────────────                            ─────────────────────────
run/detect_kinect_live.py                    tool/locateanything_server.py :8765
  Kinect 取流                              LocateAnything-3B (~6GB 显存)
  OSTrack 跟踪  ← 需要 ~/OSTrack           GPU 4（GPU 0–3 被 vLLM 占用）
  tkinter 预览
       │
       │  HTTP POST /v1/detect（JPEG + text）
       ▼
  经 SSH 隧道或公网 8765 访问
```

| 资源 | 放哪 | 说明 |
|------|------|------|
| `Embodied/` 代码 | 服务器 + 本机 | 服务器跑 API，本机跑 Kinect |
| 模型权重 | **服务器** `~/models/` | 本机 `VLM_BACKEND=remote` 时可不加载 |
| `~/OSTrack/` | **本机 only** | 跟踪在边缘跑，不上传服务器 |

---

## 2. 端口说明

| 端口 | 用途 | 公网是否开放 |
|------|------|--------------|
| **42150** | SSH 登录 | ✅ 已开放 |
| **8765** | LocateAnything API | ❌ 通常未开放（需安全组或 SSH 隧道） |

**推荐方案：SSH 隧道**（无需云平台放行 8765，走已有 42150）：

```bash
# 本机执行，保持终端不关
ssh -p 42150 -L 8765:127.0.0.1:8765 linzelong@111.4.242.8 -N
```

本机 API 地址改为 `http://127.0.0.1:8765`（不是 `111.4.242.8:42150`，42150 是 SSH 不能当 HTTP 用）。

---

## 3. 首次部署（服务器端）

### 3.1 登录与改密

```bash
ssh -p 42150 linzelong@111.4.242.8
passwd   # 首次登录后改为复杂密码
```

### 3.2 安装 Miniconda（若无 conda）

```bash
wget https://repo.anaconda.com/miniconda/Miniconda3-latest-Linux-x86_64.sh -O ~/miniconda.sh
bash ~/miniconda.sh -b -p $HOME/miniconda3
source ~/miniconda3/etc/profile.d/conda.sh
conda init bash
source ~/.bashrc
```

Conda 26+ 需接受 TOS（只需一次）：

```bash
conda tos accept --override-channels --channel https://repo.anaconda.com/pkgs/main
conda tos accept --override-channels --channel https://repo.anaconda.com/pkgs/r
```

### 3.3 上传代码与模型（本机 scp）

**代码：**

```bash
scp -P 42150 -r /home/bbncf305/eagle/Embodied \
  linzelong@111.4.242.8:~/eagle/
```

服务器路径：`~/eagle/Embodied/`（含 `tool/locateanything_server.py`、`shell/*.sh`）。

**模型**（服务器无法访问 HuggingFace 时，从本机传）：

```bash
scp -P 42150 -r /home/bbncf305/models/LocateAnything-3B/* \
  linzelong@111.4.242.8:~/models/
```

确认服务器上有 `~/models/config.json`。

> **注意**：本机模型若在 `LocateAnything-3B/` 子目录，传完后文件在 `~/models/` 根目录即可；`LA_MODEL_PATH=/home/linzelong/models`。

### 3.4 创建 conda 环境并装依赖

```bash
source ~/miniconda3/etc/profile.d/conda.sh
conda create -y -n locateanything python=3.10
conda activate locateanything

cd ~/eagle/Embodied
bash shell/deploy_locateanything_server.sh
```

或手动安装：

```bash
conda activate locateanything
pip install -U pip
pip install torch torchvision --index-url https://download.pytorch.org/whl/cu124
pip install fastapi uvicorn httpx pydantic
pip install transformers==4.57.1 tokenizers accelerate pillow sentencepiece huggingface_hub
pip install opencv-python-headless lmdb decord peft==0.12.0
```

验证 GPU（应显示 H100，且为 GPU 4）：

```bash
export CUDA_VISIBLE_DEVICES=4
python -c "import torch; print(torch.cuda.is_available(), torch.cuda.get_device_name(0))"
```

### 3.5 GPU 选择

H100-02 实测 **GPU 0–3 被 vLLM 占用**，LocateAnything 使用 **GPU 4**：

```bash
export CUDA_VISIBLE_DEVICES=4
```

---

## 4. 启停服务

配置写在 `shell/start_locateanything_server.sh` 顶部，**不必每次 export**。

| 配置项 | 默认值 |
|--------|--------|
| `CUDA_VISIBLE_DEVICES` | `4` |
| `LA_MODEL_PATH` | `/home/linzelong/models` |
| `LA_PORT` | `8765` |
| `LA_API_KEY` | 见脚本内（与本机 `VLM_API_KEY` 一致） |

### 4.1 后台启动（推荐）

```bash
cd ~/eagle/Embodied
chmod +x shell/start_locateanything_server.sh shell/stop_locateanything_server.sh

bash shell/start_locateanything_server.sh --bg
tail -f ~/la_server.log
```

等到日志出现：

```
Model loaded in X.Xs
INFO:     Application startup complete.
```

### 4.2 前台启动（调试）

```bash
bash shell/start_locateanything_server.sh
# Ctrl+C 停止
```

### 4.3 停止服务

```bash
bash ~/eagle/Embodied/shell/stop_locateanything_server.sh
```

### 4.4 重启服务

```bash
bash ~/eagle/Embodied/shell/stop_locateanything_server.sh
bash ~/eagle/Embodied/shell/start_locateanything_server.sh --bg
```

### 4.5 服务器本机健康检查

```bash
curl http://127.0.0.1:8765/health
ss -tlnp | grep 8765
```

期望：

```json
{"status":"ok","model_path":"/home/linzelong/models","gpu":"NVIDIA H100 80GB HBM3"}
```

---

## 5. 本机客户端（Kinect）

### 5.1 建立 SSH 隧道（终端 1，保持运行）

```bash
ssh -p 42150 -L 8765:127.0.0.1:8765 linzelong@111.4.242.8 -N
```

### 5.2 验证隧道（终端 2）

```bash
curl http://127.0.0.1:8765/health
```

### 5.3 配置 `run/detect_kinect_live.py`

```python
VLM_BACKEND = "remote"
VLM_SERVER_URL = "http://127.0.0.1:8765"   # 走隧道时用 127.0.0.1
VLM_API_KEY = "95e4061b9f576f0b32238bb94bc06bfa"  # 与服务器 LA_API_KEY 一致
VLM_TIMEOUT = 120.0

INFER_ONCE = True      # 启动识别 1 次 + OSTrack；按 i 重新识别
TRACKER = "ostrack"
INFER_SCALE = 0.6
```

### 5.4 运行 Kinect

```bash
conda activate locateanything
cd /home/bbncf305/eagle/Embodied
python run/detect_kinect_live.py
```

正常输出示例：

```
Using remote VLM: http://127.0.0.1:8765
Checking remote health (connect timeout 5s) ...
Remote health: {'status': 'ok', ...}
Opening Kinect serial=000030413612 ...
```

### 5.5 可选：公网直连（需云平台放行 TCP 8765）

若 `curl http://111.4.242.8:8765/health` 在本机通，可设：

```python
VLM_SERVER_URL = "http://111.4.242.8:8765"
```

无需 SSH 隧道。

---

## 6. API 说明

### GET `/health`

无需 API Key。

### POST `/v1/detect`

请求头（若设置了 `LA_API_KEY`）：`X-API-Key: <密钥>`

```json
{
  "text": "mouse",
  "mode": "phrase",
  "infer_scale": 0.6,
  "verbose": false,
  "image_base64": "<JPEG base64，不含 data: 前缀>"
}
```

响应：

```json
{
  "answer": "...",
  "boxes": [{"x1": 0, "y1": 0, "x2": 100, "y2": 100}],
  "points": [],
  "infer_ms": 312.5,
  "image_width": 1280,
  "image_height": 720
}
```

`mode`：`phrase`（多目标）| `single` | `category`

---

## 7. 运维指令速查

### 服务器端

```bash
# 激活环境
source ~/miniconda3/etc/profile.d/conda.sh
conda activate locateanything

# 服务状态
cat ~/la_server.log | tail -30
ps aux | grep locateanything_server
ss -tlnp | grep 8765
cat ~/la_server.pid 2>/dev/null

# GPU
nvidia-smi
nvidia-smi -i 4   # 只看 LocateAnything 用的卡

# 磁盘
df -h ~
du -sh ~/models

# 更新代码后重启
bash ~/eagle/Embodied/shell/stop_locateanything_server.sh
bash ~/eagle/Embodied/shell/start_locateanything_server.sh --bg
```

### 本机端

```bash
# 隧道（另开终端）
ssh -p 42150 -L 8765:127.0.0.1:8765 linzelong@111.4.242.8 -N

# 测 API
curl http://127.0.0.1:8765/health

# 跑 Kinect
conda activate locateanything
cd ~/eagle/Embodied
python run/detect_kinect_live.py
```

### 日常流程

```
1. 服务器：bash shell/start_locateanything_server.sh --bg  （长期可一直开着）
2. 本机：  ssh -L 8765:127.0.0.1:8765 ... -N             （每次用 Kinect 前开）
3. 本机：  python run/detect_kinect_live.py
4. 用完：  本机 Ctrl+C 停 Kinect；隧道终端 Ctrl+C；服务器服务可继续后台跑
```

---

## 8. 环境变量

| 变量 | 默认 | 说明 |
|------|------|------|
| `CUDA_VISIBLE_DEVICES` | `4` | 使用空闲 H100，勿占 0–3 |
| `LA_MODEL_PATH` | `/home/linzelong/models` | 含 `config.json` 的目录 |
| `LA_HOST` | `0.0.0.0` | 监听所有网卡 |
| `LA_PORT` | `8765` | API 端口 |
| `LA_API_KEY` | 见启动脚本 | 非空则客户端必须带 `X-API-Key` |

---

## 9. 故障排查

| 现象 | 原因 | 处理 |
|------|------|------|
| 本机只打印 `Using remote VLM` 后无反应 | 连不上 8765，health 超时 | 开 SSH 隧道；改 `127.0.0.1:8765` |
| `EnvironmentNameNotFound: locateanything` | conda 环境未创建 | `conda create -n locateanything python=3.10` |
| `CondaToSNonInteractiveError` | 未接受 conda TOS | 见 3.2 节 `conda tos accept` |
| `No module named cv2/decord/lmdb/peft` | 缺依赖 | `pip install opencv-python-headless lmdb decord peft==0.12.0` |
| 模型下载失败 Network unreachable | 服务器不出网 | 本机 scp 模型到 `~/models/` |
| `401 Unauthorized` | API Key 不一致 | 服务器 `LA_API_KEY` = 本机 `VLM_API_KEY` |
| OOM on GPU 0 | 与 vLLM 抢卡 | `CUDA_VISIBLE_DEVICES=4` |
| 服务器重启后 API 不可用 | 进程未自启 | 重新 `start_locateanything_server.sh --bg` |
| `tail -f` 退出后服务停了？ | 不会 | 仅 `stop` 脚本或 `kill` 会停服务 |

---

## 10. 安全提醒

- 首次登录后 `passwd` 改密；API Key 勿提交 git
- `LA_API_KEY` 建议始终启用
- 公网暴露 8765 时限制来源 IP，不要 `0.0.0.0/0` 长期裸奔
- SSH 隧道方案 API 只监听本机 `127.0.0.1:8765`，相对更安全

---

## 11. 文件清单

| 路径 | 作用 |
|------|------|
| `tool/locateanything_server.py` | FastAPI 服务入口 |
| `locateanything_client.py` | 本机 HTTP 客户端 |
| `shell/deploy_locateanything_server.sh` | 首次部署（conda + 依赖 + 模型） |
| `shell/start_locateanything_server.sh` | 启动（支持 `--bg`） |
| `shell/stop_locateanything_server.sh` | 停止后台服务 |
| `~/la_server.log` | 运行日志 |
| `~/la_server.pid` | 后台进程 PID |
