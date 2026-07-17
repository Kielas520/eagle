"""YOLO 检测 + DeepSORT / ByteTrack 多目标追踪管线。

流水线：视频帧 → YOLO 检测 → 跟踪器关联 → 带 track_id 的框列表。

与 LocateAnything + OSTrack 管线并行存在，接口输出统一的 box dict：
    {"x1", "y1", "x2", "y2", "track_id"?, "class_id"?, "class_name"?, "confidence"?}

依赖（locateanything conda 环境）：
    pip install -r requirements-yolo-track.txt

模型 / 权重路径（由调用方传入 model_path，通常来自脚本的 YOLO_MODEL）：
    YOLO 检测权重
        - 推荐：/home/qingyan/eagle_models/yolo/yolov8n.pt
        - 短名 yolov8n.pt 首次由 Ultralytics 自动下载
        - 缓存目录见 ~/.config/Ultralytics/settings.yaml 的 weights_dir
    DeepSORT ReID
        - 内置 MobileNet，随 deep-sort-realtime 包安装，无需单独指定
    ByteTrack
        - 无额外权重文件
"""

from __future__ import annotations

from abc import ABC, abstractmethod
from typing import Literal

import numpy as np

TrackerKind = Literal["deepsort", "bytetrack"]


def box_display_label(box: dict) -> str:
    """预览框标签：业务 ID + 类别名（优先 business_id）。"""
    bid = box.get("business_id")
    cls = str(box.get("class_name") or "").strip()
    if bid is not None:
        head = f"#{int(bid)}"
        return f"{head} {cls}".strip() if cls else head
    tid = box.get("track_id")
    if tid is not None:
        head = f"ID:{int(tid)}"
        return f"{head} {cls}".strip() if cls else head
    return cls or "obj"


def format_track_log(boxes: list[dict]) -> str:
    """跟踪调试：business_id / track_id + class。"""
    if not boxes:
        return "none"
    parts = []
    for b in boxes:
        bid = b.get("business_id")
        tid = b.get("track_id")
        cls = b.get("class_name", "?")
        if bid is not None:
            parts.append(f"#{bid}(tid={tid}):{cls}" if tid is not None else f"#{bid}:{cls}")
        else:
            parts.append(f"id={tid if tid is not None else '?'}:{cls}")
    return "[" + ", ".join(parts) + "]"


def format_track_xyz_log(
    boxes: list[dict],
    xyz_list: list[tuple[float, float, float] | None],
    box_center_fn,
) -> str:
    """3D 调试：business_id + XYZ + 像素中心。"""
    parts = []
    for box, xyz in zip(boxes, xyz_list):
        bid = box.get("business_id")
        tid = box.get("track_id")
        if bid is not None:
            label = f"#{int(bid)}"
        elif tid is not None:
            label = f"id={int(tid)}"
        else:
            label = f"#{len(parts) + 1}"
        if xyz is None:
            parts.append(f"{label} n/a")
            continue
        x, y, z = xyz
        cx, cy = box_center_fn(box)
        parts.append(f"{label} ({x:.3f},{y:.3f},{z:.3f}) @({cx:.0f},{cy:.0f})")
    return " | ".join(parts) if parts else "no boxes"


def _sanitize_box(box: dict, img_w: int, img_h: int, min_size: int = 4) -> dict | None:
    x1 = max(0, min(img_w, float(box["x1"])))
    y1 = max(0, min(img_h, float(box["y1"])))
    x2 = max(0, min(img_w, float(box["x2"])))
    y2 = max(0, min(img_h, float(box["y2"])))
    if x2 - x1 < min_size or y2 - y1 < min_size:
        return None
    out = {"x1": x1, "y1": y1, "x2": x2, "y2": y2}
    for key in ("track_id", "class_id", "class_name", "confidence", "business_id"):
        if key in box:
            out[key] = box[key]
    return out


def filter_tracks_by_raw(
    tracked: list[dict],
    raw: list[dict],
    min_iou: float = 0.05,
    require_raw: bool = True,
) -> list[dict]:
    """只保留与当前帧 YOLO 检测匹配的轨迹，离开视野（raw 为空）时立即清空。"""
    if require_raw and not raw:
        return []
    if not tracked:
        return []
    if not raw:
        return tracked

    matched: list[dict] = []
    for tbox in tracked:
        best = 0.0
        for rbox in raw:
            ax1, ay1, ax2, ay2 = tbox["x1"], tbox["y1"], tbox["x2"], tbox["y2"]
            bx1, by1, bx2, by2 = rbox["x1"], rbox["y1"], rbox["x2"], rbox["y2"]
            ix1, iy1 = max(ax1, bx1), max(ay1, by1)
            ix2, iy2 = min(ax2, bx2), min(ay2, by2)
            iw, ih = max(0.0, ix2 - ix1), max(0.0, iy2 - iy1)
            inter = iw * ih
            if inter <= 0:
                continue
            area_a = max(0.0, ax2 - ax1) * max(0.0, ay2 - ay1)
            area_b = max(0.0, bx2 - bx1) * max(0.0, by2 - by1)
            union = area_a + area_b - inter
            best = max(best, inter / union if union > 0 else 0.0)
        if best >= min_iou:
            matched.append(tbox)
    return matched


class BaseMultiTracker(ABC):
    label: str

    @abstractmethod
    def update(self, frame_bgr: np.ndarray, detections: list[dict]) -> list[dict]:
        """输入 YOLO 检测框，返回带 track_id 的框。"""


class DeepSortTracker(BaseMultiTracker):
    label = "DeepSORT"

    def __init__(
        self,
        max_age: int = 30,
        n_init: int = 3,
        nms_max_overlap: float = 0.5,
        max_iou_distance: float = 0.7,
    ) -> None:
        from deep_sort_realtime.deepsort_tracker import DeepSort

        self._tracker = DeepSort(
            max_age=max_age,
            n_init=n_init,
            nms_max_overlap=nms_max_overlap,
            max_iou_distance=max_iou_distance,
        )

    def update(self, frame_bgr: np.ndarray, detections: list[dict]) -> list[dict]:
        h, w = frame_bgr.shape[:2]
        ds_input = []
        for det in detections:
            x1, y1, x2, y2 = det["x1"], det["y1"], det["x2"], det["y2"]
            bw, bh = x2 - x1, y2 - y1
            if bw < 4 or bh < 4:
                continue
            cls_name = det.get("class_name", "object")
            conf = float(det.get("confidence", 0.0))
            ds_input.append([[x1, y1, bw, bh], conf, cls_name])

        tracks = self._tracker.update_tracks(ds_input, frame=frame_bgr)
        boxes: list[dict] = []
        for track in tracks:
            if not track.is_confirmed():
                continue
            ltrb = track.to_ltrb()
            box = {
                "x1": float(ltrb[0]),
                "y1": float(ltrb[1]),
                "x2": float(ltrb[2]),
                "y2": float(ltrb[3]),
                "track_id": int(track.track_id),
            }
            det_cls = getattr(track, "det_class", None)
            if det_cls is not None:
                box["class_name"] = str(det_cls)
            clean = _sanitize_box(box, w, h)
            if clean is not None:
                boxes.append(clean)
        return boxes


class ByteTrackTracker(BaseMultiTracker):
    label = "ByteTrack"

    def __init__(
        self,
        track_thresh: float = 0.5,
        track_buffer: int = 30,
        match_thresh: float = 0.8,
        frame_rate: int = 30,
    ) -> None:
        import supervision as sv

        self._tracker = sv.ByteTrack(
            track_activation_threshold=track_thresh,
            lost_track_buffer=track_buffer,
            minimum_matching_threshold=match_thresh,
            frame_rate=frame_rate,
        )

    def update(self, frame_bgr: np.ndarray, detections: list[dict]) -> list[dict]:
        import supervision as sv

        h, w = frame_bgr.shape[:2]
        if not detections:
            tracked = self._tracker.update_with_detections(sv.Detections.empty())
        else:
            xyxy = np.array(
                [[d["x1"], d["y1"], d["x2"], d["y2"]] for d in detections],
                dtype=np.float32,
            )
            conf = np.array([float(d.get("confidence", 0.0)) for d in detections], dtype=np.float32)
            cls_id = np.array([int(d.get("class_id", -1)) for d in detections], dtype=int)
            dets = sv.Detections(xyxy=xyxy, confidence=conf, class_id=cls_id)
            tracked = self._tracker.update_with_detections(dets)

        boxes: list[dict] = []
        if len(tracked) == 0:
            return boxes

        for i in range(len(tracked)):
            x1, y1, x2, y2 = tracked.xyxy[i]
            box: dict = {
                "x1": float(x1),
                "y1": float(y1),
                "x2": float(x2),
                "y2": float(y2),
            }
            if tracked.tracker_id is not None:
                box["track_id"] = int(tracked.tracker_id[i])
            if tracked.class_id is not None and int(tracked.class_id[i]) >= 0:
                box["class_id"] = int(tracked.class_id[i])
            if tracked.confidence is not None:
                box["confidence"] = float(tracked.confidence[i])
            if i < len(detections):
                if "class_name" in detections[i]:
                    box["class_name"] = detections[i]["class_name"]
            clean = _sanitize_box(box, w, h)
            if clean is not None:
                boxes.append(clean)
        return boxes


def create_multi_tracker(kind: str, fps: int = 30, **kwargs) -> BaseMultiTracker:
    kind = (kind or "bytetrack").strip().lower()
    if kind == "deepsort":
        return DeepSortTracker(**kwargs)
    if kind == "bytetrack":
        return ByteTrackTracker(frame_rate=fps, **kwargs)
    raise ValueError(f"Unknown tracker={kind!r}; use deepsort or bytetrack")


class YoloDetector:
    """Ultralytics YOLO 检测器封装。

    Args:
        model_path: 权重路径。绝对路径 / 相对 Embodied/ 路径 / 官方短名（如 yolov8n.pt）。
        conf: 置信度阈值，低于此值的检测框丢弃。
        iou: NMS IoU 阈值。
        device: "cuda" | "cpu" | "0" | ""（自动）。
        target_classes: COCO 类名白名单（小写），None 或空 = 全部类。
        lazy_load: True 时延迟到首次 detect() 再加载权重。
    """

    def __init__(
        self,
        model_path: str = "yolov8n.pt",
        conf: float = 0.25,
        iou: float = 0.45,
        device: str = "",
        target_classes: list[str] | None = None,
        imgsz: int = 0,
        lazy_load: bool = True,
    ) -> None:
        self.model_path = model_path
        self.conf = conf
        self.iou = iou
        self.device = device
        self.imgsz = imgsz
        self.target_classes = [c.strip().lower() for c in (target_classes or []) if c.strip()]
        self._model = None
        if not lazy_load:
            self._ensure_model()

    def _ensure_model(self):
        if self._model is None:
            from ultralytics import YOLO

            self._model = YOLO(self.model_path)
        return self._model

    @property
    def class_names(self) -> dict[int, str]:
        model = self._ensure_model()
        return dict(model.names)

    def detect(self, frame_bgr: np.ndarray) -> list[dict]:
        model = self._ensure_model()
        h, w = frame_bgr.shape[:2]
        results = model.predict(
            frame_bgr,
            conf=self.conf,
            iou=self.iou,
            device=self.device or None,
            imgsz=getattr(self, "imgsz", 0) or None,
            verbose=False,
        )
        detections: list[dict] = []
        for result in results:
            boxes = result.boxes
            if boxes is None or len(boxes) == 0:
                continue
            for i in range(len(boxes)):
                x1, y1, x2, y2 = boxes.xyxy[i].cpu().numpy()
                conf = float(boxes.conf[i].cpu().numpy())
                cls_id = int(boxes.cls[i].cpu().numpy())
                cls_name = model.names[cls_id]
                if self.target_classes and cls_name.lower() not in self.target_classes:
                    continue
                det = {
                    "x1": float(x1),
                    "y1": float(y1),
                    "x2": float(x2),
                    "y2": float(y2),
                    "confidence": conf,
                    "class_id": cls_id,
                    "class_name": cls_name,
                }
                clean = _sanitize_box(det, w, h)
                if clean is not None:
                    detections.append(clean)
        return detections


class YoloMultiTrackPipeline:
    """YOLO + 多目标跟踪器一体化管线。

    Args:
        model_path: 同 YoloDetector.model_path，推荐 /home/qingyan/eagle_models/yolo/yolov8n.pt。
        tracker_kind: "bytetrack" | "deepsort"。
        conf / iou / device / target_classes: 传给 YoloDetector。
        fps: 相机帧率，用于 ByteTrack 内部时间步。
        tracker_kwargs: 传给 DeepSortTracker 或 ByteTrackTracker 的额外参数。
    """

    def __init__(
        self,
        model_path: str = "yolov8n.pt",
        tracker_kind: TrackerKind = "bytetrack",
        conf: float = 0.25,
        iou: float = 0.45,
        device: str = "",
        target_classes: list[str] | None = None,
        fps: int = 30,
        imgsz: int = 0,
        tracker_kwargs: dict | None = None,
    ) -> None:
        self.detector = YoloDetector(
            model_path=model_path,
            conf=conf,
            iou=iou,
            device=device,
            target_classes=target_classes,
            imgsz=imgsz,
            lazy_load=True,
        )
        self.tracker = create_multi_tracker(tracker_kind, fps=fps, **(tracker_kwargs or {}))
        self.tracker_label = self.tracker.label

    def process(self, frame_bgr: np.ndarray) -> tuple[list[dict], list[dict]]:
        """返回 (tracked_boxes, raw_detections)。"""
        raw = self.detector.detect(frame_bgr)
        tracked = self.tracker.update(frame_bgr, raw)
        names = self.detector.class_names
        for box in tracked:
            if "class_name" not in box and "class_id" in box:
                box["class_name"] = names.get(int(box["class_id"]), "object")
        return tracked, raw
