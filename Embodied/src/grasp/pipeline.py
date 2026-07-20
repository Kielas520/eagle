"""抓取主流程（VLM / YOLO 统一调度）。

合并自 run/locate_grasp_once.py + run/yolo_grasp_once.py + run/grasp.py。
"""
from __future__ import annotations

import sys
from pathlib import Path

_LIB = Path(__file__).resolve().parents[2] / "lib"
_RUN = Path(__file__).resolve().parents[2] / "run"
for d in (_LIB, _RUN):
    if str(d) not in sys.path:
        sys.path.insert(0, str(d))


def run_grasp() -> int:
    """统一抓取入口（= 原 run/grasp.py）。"""
    from run.grasp.grasp import main  # noqa: E402

    return main()
