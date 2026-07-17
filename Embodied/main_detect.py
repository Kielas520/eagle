#!/usr/bin/env python3
"""Eagle 实时检测入口。

用法:
    python main_detect.py --mode vlm_2d
    python main_detect.py --mode yolo_3d --ros
"""
from __future__ import annotations

import sys
from pathlib import Path

_EMB = Path(__file__).resolve().parent
for d in (_EMB / "src", _EMB / "lib", _EMB / "run"):
    if str(d) not in sys.path:
        sys.path.insert(0, str(d))

if __name__ == "__main__":
    mode = sys.argv[1] if len(sys.argv) > 1 and not sys.argv[1].startswith("-") else "vlm_2d"
    sys.argv = [sys.argv[0]] + sys.argv[2:] if len(sys.argv) > 1 and mode in sys.argv[1:2] else sys.argv

    modules = {
        "vlm_2d": "src.detect.vlm_2d",
        "vlm_3d": "src.detect.vlm_3d",
        "yolo_2d": "src.detect.yolo_2d",
        "yolo_3d": "src.detect.yolo_3d",
    }
    mod = modules.get(mode, "src.detect.vlm_2d")
    import importlib
    m = importlib.import_module(mod)
    raise SystemExit(m.main())
