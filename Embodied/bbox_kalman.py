"""2D bounding-box Kalman filter with feedforward (Magpie Kalman3D pattern).

State [cx, cy, w, h, vx, vy, vw, vh] — constant-velocity model in pixel space.
Predict modes: none | manual | auto | hybrid (default).

Pure numpy; no ROS dependency.
"""

from __future__ import annotations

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
