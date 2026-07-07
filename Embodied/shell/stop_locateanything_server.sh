#!/usr/bin/env bash
# 停止 LocateAnything 后台服务

PID_FILE="${PID_FILE:-$HOME/la_server.pid}"

if [[ ! -f "$PID_FILE" ]]; then
  echo "未找到 $PID_FILE，尝试 pkill ..."
  pkill -f "tool/locateanything_server.py" && echo "已停止" || echo "没有运行中的服务"
  exit 0
fi

pid=$(cat "$PID_FILE")
if kill -0 "$pid" 2>/dev/null; then
  kill "$pid"
  echo "已停止 pid=$pid"
else
  echo "进程 $pid 不存在"
fi
rm -f "$PID_FILE"
