"""抓取目标排序。

来自 lib/grasp_targets.py。
"""
from __future__ import annotations

import sys
from pathlib import Path

_LIB = Path(__file__).resolve().parents[2] / "lib"
if str(_LIB) not in sys.path:
    sys.path.insert(0, str(_LIB))

from grasp_targets import plan_and_rank_targets  # noqa: E402, F401
