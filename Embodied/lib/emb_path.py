"""Embodied 路径引导：lib/、run/、tool/ 下模块可互相 import。"""
from __future__ import annotations

import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
LIB = ROOT / "lib"
RUN = ROOT / "run"
TOOL = ROOT / "tool"

for p in (ROOT, LIB, RUN, TOOL):
    s = str(p)
    if s not in sys.path:
        sys.path.insert(0, s)
