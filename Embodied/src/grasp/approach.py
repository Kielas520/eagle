"""MoveP 逼近规划。

来自 lib/grasp_approach.py。
"""
from __future__ import annotations

import sys
from pathlib import Path

_LIB = Path(__file__).resolve().parents[2] / "lib"
if str(_LIB) not in sys.path:
    sys.path.insert(0, str(_LIB))

from grasp_approach import (  # noqa: E402, F401
    build_y_then_x_waypoints,
    build_close_box_yaw_waypoints,
    grasp_quat_for_approach_dir,
  # noqa: E402, F401
    grasp_quat_for_approach_dir,
    grasp_quat_for_approach_dir,
)
