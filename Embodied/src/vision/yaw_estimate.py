"""物体朝向估计 — Box 边长 yaw + ArUco marker yaw 融合。

合并自 lib/box_yaw_estimate.py + lib/aruco_yaw_estimate.py。
"""
from __future__ import annotations

import sys
from pathlib import Path

_LIB = Path(__file__).resolve().parents[2] / "lib"
if str(_LIB) not in sys.path:
    sys.path.insert(0, str(_LIB))

from aruco_yaw_estimate import draw_aruco_yaw_overlay  # noqa: E402, F401
from box_yaw_estimate import estimate_box_long_edge_yaw  # noqa: E402, F401
