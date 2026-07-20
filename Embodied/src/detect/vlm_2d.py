"""VLM 实时 2D 检测。

来自 run/detect_kinect_live.py — 库函数 + if __name__ == "__main__"。
"""
from __future__ import annotations

import sys
from pathlib import Path

_LIB = Path(__file__).resolve().parents[2] / "lib"
_RUN = Path(__file__).resolve().parents[2] / "run"
for d in (_LIB, _RUN):
    if str(d) not in sys.path:
        sys.path.insert(0, str(d))

from run.detect_kinect_live import main  # noqa: E402, F401
