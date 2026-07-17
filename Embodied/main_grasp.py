#!/usr/bin/env python3
"""Eagle 抓取入口。

用法:
    python main_grasp.py --backend vlm --text "mouse"
    python main_grasp.py --backend yolo --classes mouse
    python main_grasp.py --backend vlm --loop --yes
"""
from __future__ import annotations

import sys
from pathlib import Path

# 确保 src/ lib/ run/ 可导入
_EMB = Path(__file__).resolve().parent
for d in (_EMB / "src", _EMB / "lib", _EMB / "run"):
    if str(d) not in sys.path:
        sys.path.insert(0, str(d))

if __name__ == "__main__":
    from src.grasp.pipeline import run_grasp
    raise SystemExit(run_grasp())
