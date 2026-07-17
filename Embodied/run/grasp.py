#!/usr/bin/env python3
"""Eagle 统一抓取程序。

支持两种视觉后端：
    --backend vlm    LocateAnything VLM 检测 + 抓取（原 locate_grasp_once.py）
    --backend yolo   YOLO 检测 + 抓取（原 yolo_grasp_once.py）

用法:
    python run/grasp.py --backend vlm --text "mouse"
    python run/grasp.py --backend yolo --classes mouse
    python run/grasp.py --backend vlm --preview
    python run/grasp.py --backend yolo --loop
    python run/grasp.py --backend vlm --loop --use-box-yaw --yes

Shell 入口:
    bash scripts/grasp.sh --backend vlm --text "盒子"
    bash scripts/grasp.sh --backend yolo --classes mouse --loop
"""
from __future__ import annotations

import sys
from pathlib import Path

# 确保 lib/ 和 run/ 可 import
_ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(_ROOT / "lib"))
sys.path.insert(0, str(_ROOT / "run"))
import emb_path  # noqa: F401


def main() -> int:
    # 必须先解析 --backend 以确定调用哪个模块的 main
    backend = "vlm"
    passthrough = sys.argv[1:]

    if "--backend" in passthrough:
        idx = passthrough.index("--backend")
        if idx + 1 < len(passthrough):
            backend = passthrough[idx + 1]
            passthrough = passthrough[:idx] + passthrough[idx + 2:]
    elif any(a in passthrough for a in ("-b",)):
        # 简写
        for short in ("-b",):
            if short in passthrough:
                idx = passthrough.index(short)
                if idx + 1 < len(passthrough):
                    backend = passthrough[idx + 1]
                    passthrough = passthrough[:idx] + passthrough[idx + 2:]
                break

    # 覆盖 sys.argv 让子模块的 parse_args() 正常工作
    sys.argv = [sys.argv[0]] + passthrough

    if backend == "yolo":
        from yolo_grasp_once import main as yolo_main

        return yolo_main()
    else:
        # 默认 vlm
        from locate_grasp_once import main as locate_main

        return locate_main()


if __name__ == "__main__":
    raise SystemExit(main())
