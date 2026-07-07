"""业务轨迹管理：过滤幽灵轨迹 + 按进入视野顺序分配稳定业务 ID（1, 2, …）。"""

from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np

from object_pose_algorithm import smooth_position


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
