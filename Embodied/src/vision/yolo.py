"""YOLO 检测 + ByteTrack/DeepSORT 多目标追踪。

来自 lib/yolo_multitrack.py。
"""
from __future__ import annotations

import sys
from pathlib import Path

_LIB = Path(__file__).resolve().parents[2] / "lib"
if str(_LIB) not in sys.path:
    sys.path.insert(0, str(_LIB))

from yolo_multitrack import (  # noqa: E402, F401
    YoloMultiTrackPipeline,
    box_display_label,
    filter_tracks_by_raw,
    format_track_log,
)
