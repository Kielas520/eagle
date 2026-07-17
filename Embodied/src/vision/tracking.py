"""目标追踪 — OSTrack + Kalman 前馈 + BusinessTrack。

合并自 lib/ostrack_tracker_manager.py + lib/bbox_kalman.py + lib/business_track_manager.py。
"""
from __future__ import annotations

import sys
from pathlib import Path

_LIB = Path(__file__).resolve().parents[2] / "lib"
if str(_LIB) not in sys.path:
    sys.path.insert(0, str(_LIB))

from bbox_kalman import BBoxKalmanManager  # noqa: E402, F401
from business_track_manager import BusinessTrackManager  # noqa: E402, F401
from ostrack_tracker_manager import OSTrackTrackerManager  # noqa: E402, F401
