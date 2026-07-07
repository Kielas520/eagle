"""OSTrack visual tracker wrapper (Magpie tracking_pkg core + OSTrack repo).

VLM 出框后 init session，中间每帧 track_batch 更新框。接口与 BoxTrackerManager 一致：
    reset(frame_bgr, boxes)  — VLM 校正时调用
    update(frame_bgr) -> boxes — 每相机帧调用

依赖：
  1. OSTrack 源码仓库（默认 ~/OSTrack，或环境变量 OSTRACK_PATH）
  2. 预训练权重（OSTRACK_CHECKPOINT 或构造参数 checkpoint）
  3. Magpie tracking_pkg 核心：/home/bbncf305/Magpie/src/tracking_pkg/tracking_pkg
"""

from __future__ import annotations

import os
import sys
from typing import Any

import numpy as np

MAGPIE_TRACKING_PKG = os.environ.get(
    "MAGPIE_TRACKING_PKG",
    "/home/bbncf305/Magpie/src/tracking_pkg/tracking_pkg",
)
DEFAULT_OSTRACK_PATH = os.path.join(os.path.expanduser("~"), "OSTrack")
DEFAULT_OSTRACK_CONFIG = "vitb_256_mae_ce_32x4_ep300"
DEFAULT_CHECKPOINT_CANDIDATES = [
    os.environ.get("OSTRACK_CHECKPOINT", ""),
    "/home/bbncf305/OSTrack/output/checkpoints/train/ostrack/damo/cv_vitb_video-single-object-tracking_ostrack/pytorch_model.bin",
    os.path.join(os.path.expanduser("~"), "OSTrack/output/checkpoints/train/ostrack/damo/cv_vitb_video-single-object-tracking_ostrack/pytorch_model.bin"),
    os.path.join(os.path.expanduser("~"), "OSTrack/output/checkpoints/train/ostrack/pytorch_model.bin"),
    "/home/tsingtech/OSTrack/output/checkpoints/train/ostrack/pytorch_model.bin",
]


def _resolve_checkpoint(explicit: str | None) -> str:
    if explicit and os.path.isfile(explicit):
        return explicit
    for path in DEFAULT_CHECKPOINT_CANDIDATES:
        if path and os.path.isfile(path):
            return path
    tried = [p for p in ([explicit] if explicit else []) + DEFAULT_CHECKPOINT_CANDIDATES if p]
    raise FileNotFoundError(
        "OSTrack checkpoint not found. Set OSTRACK_CHECKPOINT or pass checkpoint= to "
        f"OSTrackTrackerManager. Tried: {tried}"
    )


def _setup_import_paths(ostrack_path: str | None = None) -> str:
    root = os.path.abspath(ostrack_path or os.environ.get("OSTRACK_PATH", DEFAULT_OSTRACK_PATH))
    if not os.path.isdir(root):
        raise FileNotFoundError(
            f"OSTrack repo not found at {root}. Clone OSTrack and set OSTRACK_PATH."
        )
    if root not in sys.path:
        sys.path.insert(0, root)
    pkg = os.path.abspath(MAGPIE_TRACKING_PKG)
    if not os.path.isdir(pkg):
        raise FileNotFoundError(
            f"Magpie tracking_pkg not found at {pkg}. Set MAGPIE_TRACKING_PKG."
        )
    if pkg not in sys.path:
        sys.path.insert(0, pkg)
    return root


def _xyxy_to_xywh(box: dict, img_w: int, img_h: int, min_size: int = 8) -> tuple[float, float, float, float] | None:
    x1 = max(0, int(min(box["x1"], box["x2"])))
    y1 = max(0, int(min(box["y1"], box["y2"])))
    x2 = min(img_w, int(max(box["x1"], box["x2"])))
    y2 = min(img_h, int(max(box["y1"], box["y2"])))
    bw, bh = x2 - x1, y2 - y1
    if bw < min_size or bh < min_size:
        return None
    return float(x1), float(y1), float(bw), float(bh)


def _xywh_to_xyxy(bbox: list[float], img_w: int, img_h: int, min_size: int = 4) -> dict | None:
    x, y, w, h = bbox
    x1, y1, x2, y2 = float(x), float(y), float(x + w), float(y + h)
    x1 = max(0.0, min(img_w - 1.0, x1))
    y1 = max(0.0, min(img_h - 1.0, y1))
    x2 = max(0.0, min(float(img_w), x2))
    y2 = max(0.0, min(float(img_h), y2))
    if x2 - x1 < min_size or y2 - y1 < min_size:
        return None
    return {"x1": x1, "y1": y1, "x2": x2, "y2": y2}


class OSTrackTrackerManager:
    """VLM 检测间隔内，用 OSTrack 每帧更新框（支持多目标 batch）。"""

    def __init__(
        self,
        config: str = DEFAULT_OSTRACK_CONFIG,
        checkpoint: str | None = None,
        device: str = "cuda",
        ostrack_path: str | None = None,
        use_fp16: bool = False,
        use_compile: bool = False,
        lazy_load: bool = True,
    ) -> None:
        self.config = config
        self.checkpoint = checkpoint
        self.device = device
        self.ostrack_path = ostrack_path
        self.use_fp16 = use_fp16
        self.use_compile = use_compile
        self._model: Any = None
        self._sessions: list[Any] = []
        self.last_track_ms = 0.0
        if not lazy_load:
            self._ensure_model()

    @property
    def active(self) -> bool:
        return bool(self._sessions)

    @property
    def label(self) -> str:
        return "OSTrack"

    def _ensure_model(self) -> None:
        if self._model is not None:
            return
        _setup_import_paths(self.ostrack_path)
        from core.ostrack_tracker import OSTrackModel

        ckpt = _resolve_checkpoint(self.checkpoint)
        print(f"Loading OSTrack: config={self.config}, checkpoint={ckpt}, device={self.device}")
        self._model = OSTrackModel(
            config=self.config,
            checkpoint=ckpt,
            device=self.device,
            use_fp16=self.use_fp16,
            use_compile=self.use_compile,
        )

    def reset(self, frame_bgr: np.ndarray, boxes: list[dict]) -> None:
        """VLM 出新框时重建全部 OSTrack session。"""
        self._ensure_model()
        assert self._model is not None
        h, w = frame_bgr.shape[:2]
        self._sessions = []
        for box in boxes:
            xywh = _xyxy_to_xywh(box, w, h)
            if xywh is None:
                continue
            session = self._model.create_session()
            session.init(frame_bgr, xywh)
            self._sessions.append(session)

    def update(self, frame_bgr: np.ndarray) -> list[dict]:
        if not self._sessions or self._model is None:
            return []

        import time

        t0 = time.time()
        results = self._model.track_batch(frame_bgr, self._sessions)
        self.last_track_ms = (time.time() - t0) * 1000.0

        h, w = frame_bgr.shape[:2]
        boxes: list[dict] = []
        alive: list[Any] = []
        for session, (ok, bbox) in zip(self._sessions, results):
            if ok and bbox is not None:
                clean = _xywh_to_xyxy(bbox, w, h)
                if clean is not None:
                    boxes.append(clean)
                    alive.append(session)
        self._sessions = alive
        return boxes
