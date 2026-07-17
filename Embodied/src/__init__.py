"""Embodied 路径引导：config/、lib/、run/、tool/ 下模块可互相 import。"""
from __future__ import annotations

import os
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
LIB = ROOT / "lib"
RUN = ROOT / "run"
TOOL = ROOT / "tool"
CONFIG = ROOT / "config"

for p in (ROOT, CONFIG, LIB, RUN, TOOL):
    s = str(p)
    if s not in sys.path:
        sys.path.insert(0, s)

# 模型路径速查（可通过环境变量覆盖）
EAGLE_MODELS = Path(
    os.environ.get("EAGLE_MODELS", str(Path.home() / "eagle" / "eagle_models"))
)
LA_MODEL_PATH = Path(os.environ.get("LA_MODEL_PATH", str(EAGLE_MODELS / "LocateAnything-3B")))
YOLO_MODEL_DIR = Path(os.environ.get("YOLO_MODEL_DIR", str(EAGLE_MODELS / "yolo")))
OSTRACK_DIR = Path(os.environ.get("OSTRACK_DIR", str(EAGLE_MODELS / "ostrack")))
