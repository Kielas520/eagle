"""YOLO 3D + 深度 + 可选 ROS。

来自 run/detect_kinect_live_yolo_3d.py。
"""
from __future__ import annotations

import sys
from pathlib import Path

for d in (Path(__file__).resolve().parents[2] / "lib", Path(__file__).resolve().parents[2] / "run"):
    if str(d) not in sys.path:
        sys.path.insert(0, str(d))

from run.detect_kinect_live_yolo_3d import main  # noqa: E402, F401
