"""单次抓取执行。

来自 lib/grasp_execute.py。
"""
from __future__ import annotations

import sys
from pathlib import Path

_LIB = Path(__file__).resolve().parents[2] / "lib"
if str(_LIB) not in sys.path:
    sys.path.insert(0, str(_LIB))

from grasp_execute import execute_one_grasp  # noqa: E402, F401
