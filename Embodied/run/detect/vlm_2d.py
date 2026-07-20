#!/usr/bin/env python3
"""Kinect 实时取流 + LocateAnything 检测。

直接运行（无需命令行参数）：
    conda activate locateanything
    cd /home/qingyan/eagle/Embodied
    python run/detect_kinect_live.py

修改下方 ===== 用户配置 ===== 区域的参数即可。
"""

import os
from pathlib import Path

# =============================================================================
# 用户配置 — 修改这里的参数，保存后直接 python run/detect_kinect_live.py 启动
# =============================================================================

# 检测目标文字（自然语言描述，支持中文）
# TEXT = "the mouse next to the white bottle"
TEXT = "mouse"
# 检测模式：
#   "phrase"   — 多目标，Locate all instances（与 detect_video.py 一致，推荐）
#   "single"   — 单目标，Locate a single instance
#   "category" — 类别名列表，TEXT 用逗号分隔，如 "cup,bottle"
MODE = "phrase"

# LocateAnything 模型目录（VLM_BACKEND=local 时使用）
MODEL_PATH = os.environ.get("LA_MODEL_PATH", str(Path.home() / "eagle" / "eagle_models" / "LocateAnything-3B"))

# VLM 推理后端："local" 本机 GPU | "remote" HTTP 服务（H100 等）
VLM_BACKEND = "local"

# 远程服务地址（VLM_BACKEND=remote 时生效）；42150 是 SSH 端口，API 默认 8765
VLM_SERVER_URL = "http://127.0.0.1:8765"
VLM_API_KEY = "95e4061b9f576f0b32238bb94bc06bfa"  # 服务端 LA_API_KEY 非空时填写，HTTP API 鉴权密码，防止公网 8765 端口被陌生人随便调你的 GPU
VLM_TIMEOUT = 120.0

# Kinect 相机序列号（-1 表示不按序列号匹配，直接用 DEVICE_ID）
KINECT_SERIAL = "000030413612"

# Kinect 设备索引；-1 表示按 KINECT_SERIAL 自动查找
DEVICE_ID = -1

# Kinect 彩色流帧率，可选 5 / 15 / 30（720P 下 30fps 实测约 29.9fps）
CAMERA_FPS = 30

# True = 模式：启动时 VLM 推理 1 次，之后只靠追踪器；按 i 可手动重新识别
# False = 周期性 VLM（见 INFER_EVERY），中间帧由追踪器补框
INFER_ONCE = True

# 每 N 帧跑一次 VLM（INFER_ONCE=False 时生效）；中间帧由追踪器更新框
INFER_EVERY = 5

# VLM 推理前缩放比例，1.0=全分辨率（最准最慢），0.75/0.5 更快但略降精度
INFER_SCALE = 0.6

# 中间帧追踪器（VLM 两次推理之间每帧更新框）：
#   "none"    — 直接复用上一帧 VLM 框（与 detect_video.py 一致）
#   "csrt"    — OpenCV CSRT，轻量，易漂移
#   "ostrack" — Magpie OSTrack-256，更稳，需 OSTrack 仓库 + 权重（见 ostrack_tracker_manager.py）
TRACKER = "ostrack"

# OSTrack 配置（TRACKER="ostrack" 时生效）
OSTRACK_PATH = "~/OSTrack"
OSTRACK_CHECKPOINT = os.environ.get("OSTRACK_CHECKPOINT", str(Path.home() / "OSTrack" / "output" / "checkpoints" / "train" / "ostrack" / "damo" / "cv_vitb_video-single-object-tracking_ostrack" / "pytorch_model.bin"))
OSTRACK_CONFIG = "vitb_256_mae_ce_32x4_ep300"
OSTRACK_DEVICE = "cuda"

# 2D 卡尔曼前馈（补偿 VLM/显示延迟，预测框未来位置）
USE_KALMAN = True
# 预测模式：none | manual | auto | hybrid（manual + 实测帧间隔）
KALMAN_PREDICT_MODE = "manual"
# 固定提前量（秒）：无追踪器时建议 ~0.25–0.35（VLM 延迟）；有 OSTrack 时 ~0.05–0.12
KALMAN_MANUAL_TIME = 0.12
# 观测与滤波中心相差超过该像素则重建滤波器（防 VLM 跳变）
KALMAN_MAX_JUMP_PX = 120.0

# 是否在检测框中心画十字/圆点
SHOW_CENTER_POINT = True

# 预览窗口标题
WINDOW_TITLE = "LocateAnything + Kinect"

# 预览窗口最大宽度（像素），缩小可减轻 GUI 负担
DISPLAY_WIDTH = 640

# 叠加文字字号（中文标签、状态栏）
FONT_SIZE = 18

# 录制带框 MP4 的输出路径；None 表示不录制
RECORD_PATH = None  # 例: "examples/kinect_live_detected.mp4"

# 最长运行秒数；0 表示一直运行直到按 q 退出
MAX_SECONDS = 0

# True = 无窗口（仅录制或后台跑）；False = 弹出 tkinter 预览窗口
NO_DISPLAY = False

# True = 打印模型内部耗时统计
VERBOSE_MODEL = False

# =============================================================================
# 程序实现（一般无需修改）
# =============================================================================

import copy
import os
import sys
from pathlib import Path

_ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(_ROOT / "lib"))
import lib.emb_path  # noqa: F401
from lib.emb_path import ROOT
import threading
import time


def get_default_config() -> dict:
    """返回本模块的默认配置，供 3D 等调用方复用。"""
    return {
        "TEXT": TEXT,
        "MODE": MODE,
        "MODEL_PATH": MODEL_PATH,
        "VLM_BACKEND": VLM_BACKEND,
        "VLM_SERVER_URL": VLM_SERVER_URL,
        "VLM_API_KEY": VLM_API_KEY,
        "VLM_TIMEOUT": VLM_TIMEOUT,
        "KINECT_SERIAL": KINECT_SERIAL,
        "DEVICE_ID": DEVICE_ID,
        "CAMERA_FPS": CAMERA_FPS,
        "INFER_ONCE": INFER_ONCE,
        "INFER_EVERY": INFER_EVERY,
        "INFER_SCALE": INFER_SCALE,
        "TRACKER": TRACKER,
        "OSTRACK_PATH": OSTRACK_PATH,
        "OSTRACK_CHECKPOINT": OSTRACK_CHECKPOINT,
        "OSTRACK_CONFIG": OSTRACK_CONFIG,
        "OSTRACK_DEVICE": OSTRACK_DEVICE,
        "USE_KALMAN": USE_KALMAN,
        "KALMAN_PREDICT_MODE": KALMAN_PREDICT_MODE,
        "KALMAN_MANUAL_TIME": KALMAN_MANUAL_TIME,
        "KALMAN_MAX_JUMP_PX": KALMAN_MAX_JUMP_PX,
        "SHOW_CENTER_POINT": SHOW_CENTER_POINT,
        "WINDOW_TITLE": WINDOW_TITLE,
        "DISPLAY_WIDTH": DISPLAY_WIDTH,
        "FONT_SIZE": FONT_SIZE,
        "RECORD_PATH": RECORD_PATH,
        "MAX_SECONDS": MAX_SECONDS,
        "NO_DISPLAY": NO_DISPLAY,
        "VERBOSE_MODEL": VERBOSE_MODEL,
    }
import tkinter as tk

import cv2
import numpy as np
from PIL import Image, ImageDraw, ImageFont, ImageTk

from tool.detect.detect_by_text import sanitize_box, sanitize_boxes
from tool.detect.detect_video import infer_boxes, open_video_writer
from lib.camera.kinect import open_kinect
from lib.vision.vlm import LocateAnythingWorker

CJK_FONT_CANDIDATES = [
    "/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc",
    "/usr/share/fonts/opentype/noto/NotoSansCJK-Bold.ttc",
    "/usr/share/fonts/truetype/wqy/wqy-microhei.ttc",
    "/usr/share/fonts/truetype/arphic/uming.ttc",
]


def load_cjk_font(size: int) -> ImageFont.FreeTypeFont | ImageFont.ImageFont:
    for path in CJK_FONT_CANDIDATES:
        if os.path.exists(path):
            try:
                return ImageFont.truetype(path, size=size)
            except OSError:
                continue
    return ImageFont.load_default()


def box_center(box: dict) -> tuple[float, float]:
    return (box["x1"] + box["x2"]) / 2, (box["y1"] + box["y2"]) / 2


def _create_tracker() -> cv2.Tracker:
    if hasattr(cv2, "TrackerCSRT_create"):
        return cv2.TrackerCSRT_create()
    return cv2.legacy.TrackerCSRT_create()


class BoxTrackerManager:
    """VLM 检测间隔内，用 CSRT 每帧更新框位置。"""

    label = "CSRT"

    def __init__(self) -> None:
        self._trackers: list[cv2.Tracker] = []

    @property
    def active(self) -> bool:
        return bool(self._trackers)

    def reset(self, frame_bgr: np.ndarray, boxes: list[dict]) -> None:
        self._trackers = []
        h, w = frame_bgr.shape[:2]
        for box in boxes:
            x1 = max(0, int(box["x1"]))
            y1 = max(0, int(box["y1"]))
            x2 = min(w, int(box["x2"]))
            y2 = min(h, int(box["y2"]))
            bw, bh = x2 - x1, y2 - y1
            if bw < 8 or bh < 8:
                continue
            tracker = _create_tracker()
            if tracker.init(frame_bgr, (x1, y1, bw, bh)):
                self._trackers.append(tracker)

    def update(self, frame_bgr: np.ndarray) -> list[dict]:
        h, w = frame_bgr.shape[:2]
        boxes: list[dict] = []
        alive: list[cv2.Tracker] = []
        for tracker in self._trackers:
            ok, bbox = tracker.update(frame_bgr)
            if ok:
                x, y, bw, bh = bbox
                clean = sanitize_box({"x1": x, "y1": y, "x2": x + bw, "y2": y + bh}, w, h)
                if clean is not None:
                    boxes.append(clean)
                    alive.append(tracker)
        self._trackers = alive
        return boxes


def create_tracker_manager(kind: str):
    """Factory: none | csrt | ostrack."""
    kind = (kind or "none").strip().lower()
    if kind in ("none", "off", "false", "0"):
        return None
    if kind == "csrt":
        return BoxTrackerManager()
    if kind == "ostrack":
        from lib.vision.ostrack import OSTrackTrackerManager

        path = os.path.expanduser(OSTRACK_PATH)
        ckpt = OSTRACK_CHECKPOINT.strip() or None
        return OSTrackTrackerManager(
            config=OSTRACK_CONFIG,
            checkpoint=ckpt,
            device=OSTRACK_DEVICE,
            ostrack_path=path,
            lazy_load=True,
        )
    raise ValueError(f"Unknown TRACKER={kind!r}; use none, csrt, or ostrack")


def draw_overlay_rgb(
    frame_rgb: Image.Image,
    boxes: list[dict],
    points: list[dict],
    label: str,
    infer_fps: float,
    capture_fps: float,
    tracking: bool,
    tracker_label: str,
    kalman_label: str,
    show_center: bool,
    font: ImageFont.FreeTypeFont | ImageFont.ImageFont,
) -> Image.Image:
    vis = frame_rgb.copy()
    draw = ImageDraw.Draw(vis)
    img_w, img_h = frame_rgb.size

    for box in sanitize_boxes(boxes, img_w, img_h):
        x1, y1, x2, y2 = int(box["x1"]), int(box["y1"]), int(box["x2"]), int(box["y2"])
        draw.rectangle((x1, y1, x2, y2), outline=(0, 255, 0), width=3)
        draw.text((x1, max(0, y1 - 22)), label, fill=(0, 255, 0), font=font)

        if show_center:
            cx, cy = box_center(box)
            r = 6
            draw.ellipse((cx - r, cy - r, cx + r, cy + r), fill=(255, 255, 0), outline=(0, 255, 0), width=2)
            draw.line((cx - 10, cy, cx + 10, cy), fill=(0, 255, 0), width=2)
            draw.line((cx, cy - 10, cx, cy + 10), fill=(0, 255, 0), width=2)

    for pt in points:
        cx, cy = int(pt["x"]), int(pt["y"])
        draw.ellipse((cx - 6, cy - 6, cx + 6, cy + 6), fill=(255, 0, 0), outline=(255, 255, 255))

    track_tag = tracker_label if tracking else "reuse"
    if kalman_label:
        track_tag = f"{track_tag}+{kalman_label}"
    status = f"cap {capture_fps:.1f} fps | infer {infer_fps:.1f} fps | boxes {len(boxes)} ({track_tag})"
    draw.text((10, 8), status, fill=(255, 255, 0), font=font)
    draw.text((10, 32), "q: quit  i: infer now", fill=(200, 200, 200), font=font)
    return vis


class TkLiveViewer:
    def __init__(self, title: str, on_force_infer, display_width: int):
        self.root = tk.Tk()
        self.root.title(title)
        self.root.protocol("WM_DELETE_WINDOW", self.request_quit)
        self._photo = None
        self._quit = False
        self._on_force_infer = on_force_infer
        self.display_width = display_width

        self.label = tk.Label(self.root)
        self.label.pack()

        self.root.bind("<KeyPress-q>", lambda _e: self.request_quit())
        self.root.bind("<KeyPress-Q>", lambda _e: self.request_quit())
        self.root.bind("<Escape>", lambda _e: self.request_quit())
        self.root.bind("<KeyPress-i>", lambda _e: self._on_force_infer())
        self.root.bind("<KeyPress-I>", lambda _e: self._on_force_infer())

    def request_quit(self) -> None:
        self._quit = True

    def should_quit(self) -> bool:
        return self._quit

    def show(self, frame_rgb: Image.Image) -> None:
        if frame_rgb.width > self.display_width:
            scale = self.display_width / frame_rgb.width
            nh = max(1, int(frame_rgb.height * scale))
            frame_rgb = frame_rgb.resize((self.display_width, nh), Image.BILINEAR)
        self._photo = ImageTk.PhotoImage(frame_rgb)
        self.label.configure(image=self._photo)

    def pump_events(self) -> None:
        self.root.update_idletasks()
        self.root.update()

    def close(self) -> None:
        self.root.destroy()


class LiveInferenceThread(threading.Thread):
    def __init__(
        self,
        worker: LocateAnythingWorker,
        text: str,
        mode: str,
        infer_every: int,
        infer_scale: float,
        verbose: bool,
        infer_once: bool = False,
    ):
        super().__init__(daemon=True)
        self.worker = worker
        self.text = text
        self.mode = mode
        self.infer_every = max(1, infer_every)
        self.infer_scale = infer_scale
        self.verbose = verbose
        self.infer_once = infer_once
        self._auto_infer_pending = infer_once
        self._lock = threading.Lock()
        self._stop_event = threading.Event()
        self._force = threading.Event()
        self._pending_rgb: Image.Image | None = None
        self._frame_idx = 0
        self._last_inferred_frame = 0
        self.boxes: list[dict] = []
        self.points: list[dict] = []
        self.infer_count = 0
        self.last_infer_ms = 0.0
        self.infer_fps = 0.0
        self._inferring = False

    def submit(self, frame_rgb: Image.Image) -> None:
        with self._lock:
            self._pending_rgb = frame_rgb
            self._frame_idx += 1

    def force_infer(self) -> None:
        self._force.set()

    def stop(self) -> None:
        self._stop_event.set()

    def snapshot(self) -> tuple[list[dict], list[dict], float, float, int]:
        with self._lock:
            return (
                copy.deepcopy(self.boxes),
                copy.deepcopy(self.points),
                self.infer_fps,
                self.last_infer_ms,
                self.infer_count,
            )

    def run(self) -> None:
        while not self._stop_event.is_set():
            time.sleep(0.005)
            if self._inferring:
                continue

            with self._lock:
                frame_idx = self._frame_idx
                frame = self._pending_rgb.copy() if self._pending_rgb is not None else None
                last_inferred = self._last_inferred_frame

            if frame is None:
                continue

            forced = self._force.is_set()
            if forced:
                self._force.clear()
            elif self._auto_infer_pending:
                self._auto_infer_pending = False
            elif self.infer_once:
                continue
            elif frame_idx - last_inferred < self.infer_every:
                continue

            self._inferring = True
            t0 = time.time()
            try:
                _, boxes, points, gpu_ms = infer_boxes(
                    self.worker, frame, self.text, self.mode, self.verbose, self.infer_scale
                )
            except Exception as exc:
                print(f"[infer error] {exc}", file=sys.stderr)
            else:
                elapsed_ms = (time.time() - t0) * 1000
                with self._lock:
                    self.boxes = boxes
                    self.points = points
                    self.infer_count += 1
                    self.last_infer_ms = elapsed_ms
                    self.infer_fps = 1.0 / max(1e-6, elapsed_ms / 1000)
                    self._last_inferred_frame = frame_idx
                msg = (
                    f"[infer {self.infer_count}] frame {frame_idx}: "
                    f"{len(boxes)} box(es), {len(points)} point(s), {elapsed_ms:.0f} ms"
                )
                if gpu_ms is not None:
                    msg += f", gpu {gpu_ms:.0f} ms"
                print(msg)
            finally:
                self._inferring = False


def tkinter_available() -> bool:
    if not os.environ.get("DISPLAY"):
        return False
    try:
        root = tk.Tk()
        root.destroy()
        return True
    except tk.TclError:
        return False


def main() -> int:
    if INFER_EVERY < 1:
        print("INFER_EVERY 必须 >= 1", file=sys.stderr)
        return 1

    font = load_cjk_font(FONT_SIZE)

    if VLM_BACKEND == "remote":
        from lib.vision.vlm_client import LocateAnythingRemoteClient

        print(f"Using remote VLM: {VLM_SERVER_URL}")
        worker = LocateAnythingRemoteClient(
            VLM_SERVER_URL, timeout=VLM_TIMEOUT, api_key=VLM_API_KEY or None
        )
        try:
            print("Checking remote health (connect timeout 5s) ...")
            health = worker.health()
            print(f"Remote health: {health}")
        except Exception as exc:
            print(
                f"Error: cannot reach {VLM_SERVER_URL} — {exc}\n"
                "  1) 云平台放行 TCP 8765，或\n"
                "  2) SSH 隧道: ssh -p 42150 -L 8765:127.0.0.1:8765 linzelong@111.4.242.8 -N\n"
                "     然后设 VLM_SERVER_URL = \"http://127.0.0.1:8765\"",
                file=sys.stderr,
            )
            worker.close()
            return 1
    else:
        print(f"Loading model from {MODEL_PATH} ...")
        t0 = time.time()
        worker = LocateAnythingWorker(MODEL_PATH)
        print(f"Model loaded in {time.time() - t0:.1f}s")

    serial = None if DEVICE_ID >= 0 else KINECT_SERIAL
    print(f"Opening Kinect serial={KINECT_SERIAL} ...")
    k4a = open_kinect(serial=serial, device_id=DEVICE_ID, fps=CAMERA_FPS)
    print(
        f"Kinect opened: serial={k4a.serial}, query={TEXT!r}, "
        f"camera={CAMERA_FPS} fps, mode={MODE}, "
        f"infer={'once (i=redo)' if INFER_ONCE else f'every {INFER_EVERY} frame(s)'}, "
        f"vlm={VLM_BACKEND}, tracker={TRACKER}"
    )

    for _ in range(5):
        k4a.get_capture(timeout=1000)

    infer_thread = LiveInferenceThread(
        worker=worker,
        text=TEXT,
        mode=MODE,
        infer_every=INFER_EVERY,
        infer_scale=INFER_SCALE,
        verbose=VERBOSE_MODEL,
        infer_once=INFER_ONCE,
    )
    infer_thread.start()

    use_display = not NO_DISPLAY and tkinter_available()
    if not NO_DISPLAY and not use_display:
        print("Warning: no GUI available (DISPLAY missing?). Running headless.", file=sys.stderr)

    viewer = None
    if use_display:
        viewer = TkLiveViewer(WINDOW_TITLE, infer_thread.force_infer, DISPLAY_WIDTH)

    record_path = Path(RECORD_PATH) if RECORD_PATH else None
    writer = None
    t_start = time.time()
    capture_count = 0
    t_fps = time.time()
    capture_fps = 0.0
    frame_interval = 1.0 / max(1, CAMERA_FPS)
    tracker_mgr = create_tracker_manager(TRACKER)
    tracker_label = getattr(tracker_mgr, "label", TRACKER) if tracker_mgr else ""
    kalman_mgr = None
    kalman_label = ""
    if USE_KALMAN:
        from lib.vision.kalman import BBoxKalmanManager

        kalman_mgr = BBoxKalmanManager(
            predict_mode=KALMAN_PREDICT_MODE,
            manual_predict_time=KALMAN_MANUAL_TIME,
            max_jump_px=KALMAN_MAX_JUMP_PX,
        )
        kalman_label = kalman_mgr.label
    last_infer_count = 0
    display_points: list[dict] = []

    try:
        while True:
            if MAX_SECONDS and (time.time() - t_start) >= MAX_SECONDS:
                break
            if viewer is not None and viewer.should_quit():
                break

            t_frame = time.time()
            capture = k4a.get_capture(timeout=1000)
            if capture is None or capture.color is None:
                if viewer is not None:
                    viewer.pump_events()
                continue

            frame_bgr = cv2.cvtColor(capture.color, cv2.COLOR_BGRA2BGR)
            frame_rgb = Image.fromarray(cv2.cvtColor(frame_bgr, cv2.COLOR_BGR2RGB))
            infer_thread.submit(frame_rgb)

            det_boxes, det_points, infer_fps, _, infer_count = infer_thread.snapshot()

            if infer_count > last_infer_count:
                if det_boxes and tracker_mgr is not None:
                    tracker_mgr.reset(frame_bgr, det_boxes)
                display_points = det_points
                last_infer_count = infer_count

            if tracker_mgr is not None and tracker_mgr.active:
                raw_boxes = tracker_mgr.update(frame_bgr)
            else:
                raw_boxes = det_boxes

            img_h, img_w = frame_bgr.shape[:2]
            if kalman_mgr is not None and raw_boxes:
                display_boxes = kalman_mgr.apply(raw_boxes, img_w, img_h)
                kalman_label = kalman_mgr.label
            else:
                display_boxes = raw_boxes
                if kalman_mgr is not None and not raw_boxes:
                    display_boxes = kalman_mgr.apply([], img_w, img_h)

            capture_count += 1
            dt = time.time() - t_fps
            if dt >= 1.0:
                capture_fps = capture_count / dt
                capture_count = 0
                t_fps = time.time()

            vis_rgb = draw_overlay_rgb(
                frame_rgb,
                display_boxes,
                display_points,
                TEXT,
                infer_fps,
                capture_fps,
                tracker_mgr is not None and tracker_mgr.active,
                tracker_label,
                kalman_label if USE_KALMAN else "",
                SHOW_CENTER_POINT,
                font,
            )
            vis_bgr = cv2.cvtColor(np.array(vis_rgb), cv2.COLOR_RGB2BGR)

            if writer is None and record_path:
                h, w = vis_bgr.shape[:2]
                writer = open_video_writer(record_path, w, h, float(CAMERA_FPS))

            if writer is not None:
                writer.write(vis_bgr)

            if viewer is not None:
                viewer.show(vis_rgb)
                viewer.pump_events()
                elapsed = time.time() - t_frame
                sleep_s = frame_interval - elapsed
                if sleep_s > 0:
                    time.sleep(sleep_s)
            else:
                time.sleep(0.001)

    finally:
        infer_thread.stop()
        infer_thread.join(timeout=60.0)
        if hasattr(worker, "close"):
            worker.close()
        k4a.stop()
        if writer is not None:
            writer.release()
        if viewer is not None:
            viewer.close()

    print(f"Stopped. Total inferences: {infer_thread.infer_count}")
    if record_path:
        print(f"Recording saved: {record_path}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
