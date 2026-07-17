"""LocateAnything VLM — 本地推理 Worker + 远程 HTTP Client。

合并自 lib/locateanything_worker.py + lib/locateanything_client.py。
"""
from __future__ import annotations

import sys
from pathlib import Path

# 确保 lib/ 可导入（过渡期，后续迁移完毕移除）
_LIB = Path(__file__).resolve().parents[2] / "lib"
if str(_LIB) not in sys.path:
    sys.path.insert(0, str(_LIB))

from locateanything_client import LocateAnythingRemoteClient  # noqa: E402, F401
from locateanything_worker import LocateAnythingWorker  # noqa: E402, F401
