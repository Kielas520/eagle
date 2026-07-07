#!/usr/bin/env bash
# LocateAnything-3B 服务部署脚本（在 H100 服务器上执行）
# 用法：
#   cd ~/eagle/Embodied   # 或 ~/eagle
#   bash shell/deploy_locateanything_server.sh

set -euo pipefail

# 自动识别代码目录（兼容 scp 到 ~/eagle 或 ~/eagle/Embodied）
if [[ -f "${REPO_DIR:-}/tool/locateanything_server.py" ]]; then
  :
elif [[ -f "$HOME/eagle/Embodied/tool/locateanything_server.py" ]]; then
  REPO_DIR="$HOME/eagle/Embodied"
elif [[ -f "$HOME/eagle/tool/locateanything_server.py" ]]; then
  REPO_DIR="$HOME/eagle"
else
  echo "找不到 tool/locateanything_server.py"
  echo "请先 scp 上传代码到 ~/eagle 或 ~/eagle/Embodied"
  exit 1
fi

MODEL_DIR="${LA_MODEL_PATH:-$HOME/models/LocateAnything-3B}"
CONDA_ENV="${CONDA_ENV:-locateanything}"
LA_PORT="${LA_PORT:-8765}"
LA_API_KEY="${LA_API_KEY:-}"
CUDA_VISIBLE_DEVICES="${CUDA_VISIBLE_DEVICES:-4}"

echo "========== 0. 路径 =========="
echo "REPO_DIR=$REPO_DIR"
echo "MODEL_DIR=$MODEL_DIR"
echo "CONDA_ENV=$CONDA_ENV"

echo ""
echo "========== 1. 硬件检查 =========="
uname -a
command -v nvidia-smi >/dev/null && nvidia-smi -L && nvidia-smi --query-gpu=name,memory.total,driver_version --format=csv
echo "CPU cores: $(nproc)"
free -h | head -2
df -h "$HOME" | tail -1

echo ""
echo "========== 2. Conda 环境 =========="
if ! command -v conda >/dev/null; then
  echo "未找到 conda。请先安装 Miniconda："
  echo "  wget https://repo.anaconda.com/miniconda/Miniconda3-latest-Linux-x86_64.sh -O ~/miniconda.sh"
  echo "  bash ~/miniconda.sh -b -p \$HOME/miniconda3"
  echo "  source ~/miniconda3/etc/profile.d/conda.sh && conda init bash"
  exit 1
fi
# shellcheck disable=SC1091
source "$(conda info --base)/etc/profile.d/conda.sh"

if ! conda env list | awk '{print $1}' | grep -qx "${CONDA_ENV}"; then
  echo "创建 conda 环境 ${CONDA_ENV} (python=3.10) ..."
  conda create -y -n "${CONDA_ENV}" python=3.10
else
  echo "conda 环境已存在: ${CONDA_ENV}"
fi

conda activate "${CONDA_ENV}"
echo "当前 Python: $(which python) ($(python --version))"
if [[ "$(python -c 'import sys; print(sys.version_info[:2] >= (3, 13))')" == "True" ]]; then
  echo "错误: 未进入 ${CONDA_ENV}，仍在 Python 3.13。请检查 conda activate。"
  exit 1
fi

echo ""
echo "========== 3. Python 依赖（装在 ${CONDA_ENV} 内）=========="
cd "$REPO_DIR"
pip install -U pip
pip install torch torchvision --index-url https://download.pytorch.org/whl/cu124
pip install fastapi uvicorn httpx pydantic
pip install transformers==4.57.1 tokenizers accelerate pillow sentencepiece huggingface_hub
pip install opencv-python-headless lmdb decord peft==0.12.0
pip install -e . 2>/dev/null || true

python -c "import torch; print('torch', torch.__version__, 'cuda', torch.cuda.is_available())"

echo ""
echo "========== 4. 模型权重 =========="
if [[ ! -d "$MODEL_DIR" ]] || [[ ! -f "$MODEL_DIR/config.json" ]]; then
  echo "下载模型到 $MODEL_DIR ..."
  mkdir -p "$(dirname "$MODEL_DIR")"
  huggingface-cli download nvidia/LocateAnything-3B --local-dir "$MODEL_DIR"
else
  echo "模型已存在: $MODEL_DIR"
fi

echo ""
echo "========== 5. 启动命令（复制执行）=========="
export LA_MODEL_PATH="$MODEL_DIR"
export LA_PORT="$LA_PORT"
export LA_HOST="0.0.0.0"
export CUDA_VISIBLE_DEVICES="$CUDA_VISIBLE_DEVICES"
[[ -n "$LA_API_KEY" ]] && export LA_API_KEY

echo "conda activate ${CONDA_ENV}"
echo "cd $REPO_DIR"
echo "export CUDA_VISIBLE_DEVICES=$CUDA_VISIBLE_DEVICES"
echo "export LA_MODEL_PATH=$MODEL_DIR"
echo "export LA_PORT=$LA_PORT"
echo "export LA_API_KEY=\$(openssl rand -hex 16)   # 或沿用已有 key"
echo "python tool/locateanything_server.py"
echo ""
echo "健康检查: curl http://127.0.0.1:${LA_PORT}/health"
echo ""
echo "后台运行:"
echo "  nohup env CUDA_VISIBLE_DEVICES=$CUDA_VISIBLE_DEVICES LA_MODEL_PATH=$MODEL_DIR LA_PORT=$LA_PORT LA_API_KEY=\$LA_API_KEY \\"
echo "    python tool/locateanything_server.py > ~/la_server.log 2>&1 &"
