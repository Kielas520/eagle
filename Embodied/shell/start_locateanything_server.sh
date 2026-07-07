#!/usr/bin/env bash
# H100 上一键启动 LocateAnything 服务
# 用法：
#   cd ~/eagle/Embodied
#   bash shell/start_locateanything_server.sh          # 前台
#   bash shell/start_locateanything_server.sh --bg     # 后台

set -euo pipefail

# =============================================================================
# 服务配置（改这里即可，不必每次 export）
# =============================================================================
CUDA_VISIBLE_DEVICES="${CUDA_VISIBLE_DEVICES:-4}"
LA_MODEL_PATH="${LA_MODEL_PATH:-/home/linzelong/models}"
LA_PORT="${LA_PORT:-8765}"
LA_HOST="${LA_HOST:-0.0.0.0}"
# API 鉴权密钥：本机 run/detect_kinect_live.py 的 VLM_API_KEY 必须与此一致
LA_API_KEY="${LA_API_KEY:-95e4061b9f576f0b32238bb94bc06bfa}"
CONDA_ENV="${CONDA_ENV:-locateanything}"
REPO_DIR="${REPO_DIR:-$HOME/eagle/Embodied}"
LOG_FILE="${LOG_FILE:-$HOME/la_server.log}"
PID_FILE="${PID_FILE:-$HOME/la_server.pid}"

# =============================================================================

source "$HOME/miniconda3/etc/profile.d/conda.sh"
conda activate "$CONDA_ENV"
cd "$REPO_DIR"

export CUDA_VISIBLE_DEVICES LA_MODEL_PATH LA_PORT LA_HOST LA_API_KEY

if [[ "${1:-}" == "--bg" ]]; then
  if [[ -f "$PID_FILE" ]] && kill -0 "$(cat "$PID_FILE")" 2>/dev/null; then
    echo "服务已在运行 (pid=$(cat "$PID_FILE"))"
    echo "停止: bash shell/stop_locateanything_server.sh"
    exit 0
  fi
  nohup python tool/locateanything_server.py > "$LOG_FILE" 2>&1 &
  echo $! > "$PID_FILE"
  echo "后台启动 pid=$(cat "$PID_FILE")"
  echo "日志: tail -f $LOG_FILE"
  echo "健康: curl http://127.0.0.1:${LA_PORT}/health"
  exit 0
fi

echo "GPU=$CUDA_VISIBLE_DEVICES  model=$LA_MODEL_PATH  port=$LA_PORT"
echo "前台运行 (Ctrl+C 停止)；后台请用: bash shell/start_locateanything_server.sh --bg"
python tool/locateanything_server.py
