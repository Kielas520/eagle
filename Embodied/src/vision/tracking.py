"""OSTrack visual tracker wrapper (Magpie tracking_pkg core + OSTrack repo).

VLM 出框后 init session，中间每帧 track_batch 更新框。接口与 BoxTrackerManager 一致：
    reset(frame_bgr, boxes)  — VLM 校正时调用
    update(frame_bgr) -> boxes — 每相机帧调用

依赖：
  1. OSTrack 源码仓库（默认 ~/OSTrack，或环境变量 OSTRACK_PATH）
  2. 预训练权重（OSTRACK_CHECKPOINT 或构造参数 checkpoint）
  3. Magpie tracking_pkg 核心：/home/qingyan/Magpie/src/tracking_pkg/tracking_pkg
"""

from __future__ import annotations

import os
import sys
from typing import Any

import numpy as np

_ENGINE_DIR = os.path.dirname(os.path.abspath(__file__))
    "_ENGINE_DIR = os.path.dirname(os.path.abspath(__file__))
    "/home/qingyan/Magpie/src/tracking_pkg/tracking_pkg",
)
DEFAULT_OSTRACK_PATH = os.path.join(os.path.expanduser("~"), "OSTrack")
DEFAULT_OSTRACK_CONFIG = "vitb_256_mae_ce_32x4_ep300"
DEFAULT_CHECKPOINT_CANDIDATES = [
    os.environ.get("OSTRACK_CHECKPOINT", ""),
    "/home/qingyan/OSTrack/output/checkpoints/train/ostrack/damo/cv_vitb_video-single-object-tracking_ostrack/pytorch_model.bin",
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
    pkg = os.path.abspath(_ENGINE_DIR = os.path.dirname(os.path.abspath(__file__))
    if not os.path.isdir(pkg):
        raise FileNotFoundError(
            f"Magpie tracking_pkg not found at {pkg}. Set _ENGINE_DIR = os.path.dirname(os.path.abspath(__file__))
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

        _saved = {}
        for _key in list(sys.modules):
            if _key == "lib" or _key.startswith("lib."):
                _saved[_key] = sys.modules.pop(_key)

        try:
            from _ostrack_engine import OSTrackModel

            ckpt = _resolve_checkpoint(self.checkpoint)
            print(f"Loading OSTrack: config={self.config}, checkpoint={ckpt}, device={self.device}")
            self._model = OSTrackModel(
                config=self.config,
                checkpoint=ckpt,
                device=self.device,
                use_fp16=self.use_fp16,
                use_compile=self.use_compile,
            )
        finally:
            sys.modules.update(_saved)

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



State [cx, cy, w, h, vx, vy, vw, vh] — constant-velocity model in pixel space.
Predict modes: none | manual | auto | hybrid (default).

Pure numpy; no ROS dependency.
"""


import time
from typing import Optional

import numpy as np


def box_to_cxcywh(box: dict) -> tuple[float, float, float, float]:
    x1, y1, x2, y2 = float(box["x1"]), float(box["y1"]), float(box["x2"]), float(box["y2"])
    w = max(1.0, x2 - x1)
    h = max(1.0, y2 - y1)
    return (x1 + x2) * 0.5, (y1 + y2) * 0.5, w, h


def cxcywh_to_box(cx: float, cy: float, w: float, h: float) -> dict:
    hw, hh = w * 0.5, h * 0.5
    return {"x1": cx - hw, "y1": cy - hh, "x2": cx + hw, "y2": cy + hh}


_BOX_META_KEYS = ("track_id", "class_name", "class_id", "confidence", "business_id")


def _extract_box_meta(box: dict) -> dict:
    return {k: box[k] for k in _BOX_META_KEYS if k in box}


def _with_box_meta(box: dict, meta: dict) -> dict:
    out = dict(box)
    out.update(meta)
    return out


def box_iou(a: dict, b: dict) -> float:
    ax1, ay1, ax2, ay2 = a["x1"], a["y1"], a["x2"], a["y2"]
    bx1, by1, bx2, by2 = b["x1"], b["y1"], b["x2"], b["y2"]
    ix1, iy1 = max(ax1, bx1), max(ay1, by1)
    ix2, iy2 = min(ax2, bx2), min(ay2, by2)
    iw, ih = max(0.0, ix2 - ix1), max(0.0, iy2 - iy1)
    inter = iw * ih
    if inter <= 0:
        return 0.0
    area_a = max(0.0, ax2 - ax1) * max(0.0, ay2 - ay1)
    area_b = max(0.0, bx2 - bx1) * max(0.0, by2 - by1)
    union = area_a + area_b - inter
    return inter / union if union > 0 else 0.0


class BBoxKalman2D:
    """Single 2D box Kalman with center+size CV model."""

    DETECTING_THRESHOLD = 5

    def __init__(
        self,
        box: dict,
        predict_mode: str = "hybrid",
        manual_predict_time: float = 0.15,
    ) -> None:
        cx, cy, w, h = box_to_cxcywh(box)
        self.predict_mode = predict_mode
        self.manual_predict_time = manual_predict_time
        self.system_delay = 0.0
        self.frame_count = 1
        self.last_raw = np.array([cx, cy, w, h], dtype=np.float64)
        self.meta = _extract_box_meta(box)

        self.x = np.array([cx, cy, w, h, 0.0, 0.0, 0.0, 0.0], dtype=np.float64)
        self.P = np.diag(
            [0.5, 0.5, 0.5, 0.5, 2.0, 2.0, 2.0, 2.0]
        ).astype(np.float64)
        self.H = np.zeros((4, 8), dtype=np.float64)
        for i in range(4):
            self.H[i, i] = 1.0
        self.I = np.eye(8, dtype=np.float64)

    def predict(self, dt: float, q_pos: float = 4.0, q_vel: float = 25.0) -> None:
        self.system_delay = dt
        F = np.eye(8, dtype=np.float64)
        for i in range(4):
            F[i, i + 4] = dt

        qp = (q_pos**2) * (dt**3) / 3.0
        qv = (q_vel**2) * dt
        qc = (q_pos**2) * (dt**2) / 2.0
        Q = np.zeros((8, 8), dtype=np.float64)
        for i in range(4):
            Q[i, i] = qp
            Q[i, i + 4] = qc
            Q[i + 4, i] = qc
            Q[i + 4, i + 4] = qv

        self.x = F @ self.x
        self.P = F @ self.P @ F.T + Q

    def update(self, box: dict, r_pos: float = 6.0, r_size: float = 8.0) -> None:
        cx, cy, w, h = box_to_cxcywh(box)
        z = np.array([cx, cy, w, h], dtype=np.float64)
        self.last_raw = z.copy()
        self.meta = _extract_box_meta(box)
        self.frame_count += 1

        R = np.diag([r_pos**2, r_pos**2, r_size**2, r_size**2])
        y = z - self.H @ self.x
        S = self.H @ self.P @ self.H.T + R
        K = self.P @ self.H.T @ np.linalg.inv(S)
        self.x = self.x + K @ y
        self.P = (self.I - K @ self.H) @ self.P

    def center_jump_px(self, box: dict) -> float:
        cx, cy, _, _ = box_to_cxcywh(box)
        return float(np.hypot(cx - self.x[0], cy - self.x[1]))

    def get_smoothed_box(self) -> dict:
        return _with_box_meta(cxcywh_to_box(self.x[0], self.x[1], self.x[2], self.x[3]), self.meta)

    def get_future_box(self) -> dict:
        if self.frame_count < self.DETECTING_THRESHOLD:
            return _with_box_meta(cxcywh_to_box(self.x[0], self.x[1], self.x[2], self.x[3]), self.meta)

        if self.predict_mode == "manual":
            t = self.manual_predict_time
        elif self.predict_mode == "auto":
            t = self.system_delay
        elif self.predict_mode == "hybrid":
            t = self.manual_predict_time + self.system_delay
        else:
            t = 0.0

        if t <= 0:
            return _with_box_meta(cxcywh_to_box(self.x[0], self.x[1], self.x[2], self.x[3]), self.meta)

        # 用最新观测位置 + 滤波速度做前馈（比纯滤波状态更跟手）
        cx = self.last_raw[0] + self.x[4] * t
        cy = self.last_raw[1] + self.x[5] * t
        w = max(4.0, self.last_raw[2] + self.x[6] * t)
        h = max(4.0, self.last_raw[3] + self.x[7] * t)
        return _with_box_meta(cxcywh_to_box(cx, cy, w, h), self.meta)


class BBoxKalmanManager:
    """Multi-object 2D Kalman with IoU matching and feedforward display boxes."""

    def __init__(
        self,
        predict_mode: str = "hybrid",
        manual_predict_time: float = 0.15,
        max_jump_px: float = 120.0,
        coast_timeout_sec: float = 0.5,
    ) -> None:
        self.predict_mode = predict_mode
        self.manual_predict_time = manual_predict_time
        self.max_jump_px = max_jump_px
        self.coast_timeout_sec = coast_timeout_sec
        self._filters: list[BBoxKalman2D] = []
        self._last_wall: Optional[float] = None
        self.last_lead_ms = 0.0

    @property
    def active(self) -> bool:
        return bool(self._filters)

    @property
    def label(self) -> str:
        if not self._filters:
            return "KF"
        f = self._filters[0]
        if f.predict_mode == "none":
            t = 0.0
        elif f.predict_mode == "manual":
            t = f.manual_predict_time
        elif f.predict_mode == "auto":
            t = f.system_delay
        else:
            t = f.manual_predict_time + f.system_delay
        return f"KF{int(t * 1000)}ms"

    def reset(self, boxes: list[dict]) -> None:
        self._filters = [
            BBoxKalman2D(b, self.predict_mode, self.manual_predict_time) for b in boxes
        ]
        self._last_wall = time.time()

    def _dt(self) -> float:
        now = time.time()
        if self._last_wall is None:
            self._last_wall = now
            return 1.0 / 30.0
        dt = max(1e-4, now - self._last_wall)
        self._last_wall = now
        return dt

    def _match(self, obs_boxes: list[dict]) -> list[tuple[Optional[int], dict]]:
        """Greedy IoU match: existing filter index -> observation box."""
        if not self._filters:
            return [(-1, b) for b in obs_boxes]

        pairs: list[tuple[float, int, int]] = []
        for fi, f in enumerate(self._filters):
            pred = f.get_smoothed_box()
            for oi, ob in enumerate(obs_boxes):
                pairs.append((box_iou(pred, ob), fi, oi))
        pairs.sort(reverse=True, key=lambda x: x[0])

        used_f: set[int] = set()
        used_o: set[int] = set()
        match_obs: dict[int, int] = {}

        for iou, fi, oi in pairs:
            if iou < 0.05 or fi in used_f or oi in used_o:
                continue
            match_obs[fi] = oi
            used_f.add(fi)
            used_o.add(oi)

        result: list[tuple[Optional[int], dict]] = []
        for oi, ob in enumerate(obs_boxes):
            fi = next((fi for fi, oj in match_obs.items() if oj == oi), None)
            result.append((fi, ob))
        return result

    def apply(self, obs_boxes: list[dict], img_w: int, img_h: int) -> list[dict]:
        """Predict → update with observations → return feedforward boxes."""
        dt = self._dt()

        if not obs_boxes:
            if not self._filters:
                return []
            for f in self._filters:
                f.predict(dt)
            if dt < self.coast_timeout_sec:
                return [self._clamp(f.get_future_box(), img_w, img_h) for f in self._filters]
            self._filters = []
            return []

        if not self._filters:
            self.reset(obs_boxes)
            return [self._clamp(f.get_future_box(), img_w, img_h) for f in self._filters]

        for f in self._filters:
            f.predict(dt)

        matched = self._match(obs_boxes)
        new_filters: list[BBoxKalman2D] = []
        out: list[dict] = []

        for fi, ob in matched:
            if fi is not None and fi < len(self._filters) and self._filters[fi].center_jump_px(ob) <= self.max_jump_px:
                kf = self._filters[fi]
                kf.update(ob)
            else:
                kf = BBoxKalman2D(ob, self.predict_mode, self.manual_predict_time)
            new_filters.append(kf)

        self._filters = new_filters
        if self._filters:
            t = self._filters[0].manual_predict_time + (
                self._filters[0].system_delay if self.predict_mode in ("auto", "hybrid") else 0
            )
            if self.predict_mode == "auto":
                t = self._filters[0].system_delay
            elif self.predict_mode == "none":
                t = 0
            self.last_lead_ms = t * 1000.0

        for f in self._filters:
            out.append(self._clamp(f.get_future_box(), img_w, img_h))
        return out

    @staticmethod
    def _clamp(box: dict, img_w: int, img_h: int) -> dict:
        x1 = max(0.0, min(img_w - 1.0, box["x1"]))
        y1 = max(0.0, min(img_h - 1.0, box["y1"]))
        x2 = max(0.0, min(float(img_w), box["x2"]))
        y2 = max(0.0, min(float(img_h), box["y2"]))
        if x2 <= x1 + 4:
            x2 = x1 + 4
        if y2 <= y1 + 4:
            y2 = y1 + 4
        out = {"x1": x1, "y1": y1, "x2": x2, "y2": y2}
        for k in _BOX_META_KEYS:
            if k in box:
                out[k] = box[k]
        return out




from dataclasses import dataclass, field

import numpy as np

from lib.camera.pose3d import smooth_position


def _box_area(box: dict) -> float:
    return max(0.0, float(box["x2"]) - float(box["x1"])) * max(
        0.0, float(box["y2"]) - float(box["y1"])
    )


def _box_cx(box: dict) -> float:
    return (float(box["x1"]) + float(box["x2"])) * 0.5


@dataclass
class _TrackState:
    track_id: int
    hits: int = 0
    miss: int = 0
    first_seen_frame: int = 0
    entry_cx: float = 0.0
    business_id: int | None = None
    pending_confirm: bool = False


class BusinessTrackManager:
    """将 ByteTrack/DeepSORT 的 track_id 映射为按进入顺序稳定的 business_id。

    - 连续命中 ``min_hits`` 帧后才确认，过滤单帧幽灵轨迹
    - 按首次稳定确认的先后顺序分配 business_id = 1, 2, …
    - 可选 ``max_tracks`` 限制同时活跃业务目标数（传送带两只鼠等）
    """

    def __init__(
        self,
        min_hits: int = 5,
        min_area_px: float = 400.0,
        max_tracks: int = 2,
        lost_grace_frames: int = 45,
        entry_sort: str = "frame",
    ) -> None:
        self.min_hits = max(1, min_hits)
        self.min_area_px = min_area_px
        self.max_tracks = max(0, max_tracks)
        self.lost_grace_frames = max(1, lost_grace_frames)
        self.entry_sort = entry_sort
        self._states: dict[int, _TrackState] = {}
        self._next_business_id = 1
        self._frame_idx = 0

    def reset(self) -> None:
        self._states.clear()
        self._next_business_id = 1
        self._frame_idx = 0

    def _confirm_pending(self) -> None:
        pending = [
            s for s in self._states.values() if s.pending_confirm and s.business_id is None
        ]
        if not pending:
            return
        if self.entry_sort == "cx_desc":
            pending.sort(key=lambda s: (-s.entry_cx, s.first_seen_frame))
        else:
            pending.sort(key=lambda s: (s.first_seen_frame, -s.entry_cx))
        for state in pending:
            if self.max_tracks and self._next_business_id > self.max_tracks:
                break
            state.business_id = self._next_business_id
            state.pending_confirm = False
            self._next_business_id += 1

    def apply(self, boxes: list[dict], img_w: int, img_h: int) -> list[dict]:
        self._frame_idx += 1
        seen: set[int] = set()

        for box in boxes:
            tid = box.get("track_id")
            if tid is None:
                continue
            tid = int(tid)
            if _box_area(box) < self.min_area_px:
                continue

            seen.add(tid)
            state = self._states.get(tid)
            if state is None:
                state = _TrackState(
                    track_id=tid,
                    first_seen_frame=self._frame_idx,
                    entry_cx=_box_cx(box),
                )
                self._states[tid] = state

            state.hits += 1
            state.miss = 0
            if state.hits >= self.min_hits and state.business_id is None and not state.pending_confirm:
                if not self.max_tracks or self._next_business_id <= self.max_tracks:
                    state.pending_confirm = True

        for tid, state in list(self._states.items()):
            if tid in seen:
                continue
            state.miss += 1
            if state.miss > self.lost_grace_frames:
                del self._states[tid]

        self._confirm_pending()

        out: list[dict] = []
        for box in boxes:
            tid = box.get("track_id")
            if tid is None:
                continue
            state = self._states.get(int(tid))
            if state is None or state.business_id is None:
                continue
            merged = dict(box)
            merged["business_id"] = int(state.business_id)
            out.append(merged)

        out.sort(key=lambda b: int(b["business_id"]))
        return out


class BusinessXYZSmoother:
    """按 business_id 维护 XYZ 平滑状态（避免列表序号错位）。"""

    def __init__(self, alpha: float) -> None:
        self.alpha = alpha
        self._prev: dict[int, np.ndarray] = {}

    def reset(self) -> None:
        self._prev.clear()

    def apply(
        self,
        boxes: list[dict],
        xyz_list: list[tuple[float, float, float] | None],
    ) -> list[tuple[float, float, float] | None]:
        out: list[tuple[float, float, float] | None] = []
        active: set[int] = set()
        for box, xyz in zip(boxes, xyz_list):
            bid = box.get("business_id")
            if bid is None:
                out.append(None)
                continue
            bid = int(bid)
            active.add(bid)
            if xyz is None:
                out.append(None)
                continue
            cur = np.array(xyz, dtype=np.float64)
            sm = smooth_position(cur, self._prev.get(bid), self.alpha)
            self._prev[bid] = sm
            out.append((float(sm[0]), float(sm[1]), float(sm[2])))
        for bid in list(self._prev.keys()):
            if bid not in active:
                del self._prev[bid]
        return out
