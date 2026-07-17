#!/usr/bin/env python3
"""Kinect 实时取流 + YOLO 检测 + DeepSORT/ByteTrack 多目标追踪（2D）。

与 detect_kinect_live.py（LocateAnything + OSTrack）并行，不修改原管线。

直接运行：
    conda activate locateanything
    cd /home/qingyan/eagle/Embodied
    python run/detect_kinect_live_yolo.py

首次使用短名权重（如 yolov8n.pt）时，Ultralytics 会自动从 GitHub 下载。
"""

import os
from pathlib import Path

# =============================================================================
# 用户配置 — 修改这里的参数，保存后直接 python run/detect_kinect_live_yolo.py 启动
# =============================================================================
#
# ── 权重 / 模型路径说明 ─────────────────────────────────────────────────────
#
# 【YOLO 检测权重】参数 YOLO_MODEL
#   推荐目录（与 LocateAnything 同级）：/home/qingyan/eagle_models/yolo/
#   支持三种写法（Ultralytics 按序解析）：
#     1) 绝对路径（推荐，便于管理）
#        例：/home/qingyan/eagle_models/yolo/yolov8n.pt
#     2) 相对路径（相对运行时的 Embodied/ 工作目录）
#        例：models/yolo/yolov8n.pt
#     3) 官方短名（首次自动下载）
#        例：yolov8n.pt / yolov8s.pt / yolov8m.pt
#   自动下载时的查找与缓存顺序：
#     a) 当前工作目录下是否存在该文件
#     b) {weights_dir}/{文件名}（weights_dir 默认 weights/，可在
#        ~/.config/Ultralytics/settings.yaml 修改）
#     c) 从 GitHub ultralytics/assets 下载到上述目录
#   官方 COCO 预训练权重下载页：
#     https://github.com/ultralytics/assets/releases
#   自训练权重：将 best.pt 转为上述路径，并同步修改 TARGET_CLASSES。
#
# 【DeepSORT ReID 权重】无需手动配置
#   deep-sort-realtime 内置 MobileNet embedder，权重随 pip 包安装在：
#     {conda}/lib/python3.10/site-packages/deep_sort_realtime/embedder/weights/
#   仅 TRACKER="deepsort" 时使用。
#
# 【ByteTrack】无额外模型文件，纯 IoU + 卡尔曼关联。
#
# ── YOLO 检测 ───────────────────────────────────────────────────────────────

# YOLO 权重路径（见上方说明）
YOLO_MODEL = os.environ.get("YOLO_MODEL", str(Path.home() / "eagle" / "eagle_models" / "yolo" / "yolov8s.pt"))

YOLO_CONF = 0.12
YOLO_IOU = 0.45
YOLO_DEVICE = "cuda"
YOLO_IMGSZ = 1280

TARGET_CLASSES = "mouse"

DEBUG_DETECT = True
DEBUG_DETECT_INTERVAL = 1.0

# ── 多目标跟踪器 ────────────────────────────────────────────────────────────

TRACKER = "bytetrack"

DEEPSORT_MAX_AGE = 30
DEEPSORT_N_INIT = 5
DEEPSORT_MAX_IOU = 0.7

BYTETRACK_THRESH = 0.12
BYTETRACK_BUFFER = 45
BYTETRACK_MATCH = 0.85

# ── 业务 ID（按进入视野顺序 1/2/…）──────────────────────────────────────────

USE_BUSINESS_ID = True
BUSINESS_MIN_HITS = 5
BUSINESS_MIN_AREA = 400
BUSINESS_MAX_TRACKS = 2
BUSINESS_LOST_GRACE = 45

REQUIRE_RAW_DETECTION = True
RAW_MATCH_IOU = 0.05
KALMAN_COAST_ON_EMPTY = False

# ── Kinect 相机 ─────────────────────────────────────────────────────────────

# 设备序列号；DEVICE_ID >= 0 时本项忽略
KINECT_SERIAL = "000030413612"
# 设备索引；-1 = 按 KINECT_SERIAL 查找，>=0 = 直接用该索引
DEVICE_ID = -1
# 彩色流帧率：5 | 15 | 30
CAMERA_FPS = 30

# ── 2D 卡尔曼前馈（可选，仅影响预览框位置）────────────────────────────────

USE_KALMAN = True
# 预测模式：none | manual | auto | hybrid
KALMAN_PREDICT_MODE = "manual"
# 固定提前量（秒）；YOLO 管线延迟低，建议 0.05–0.12
KALMAN_MANUAL_TIME = 0.08
# 观测跳变超过该像素时重建滤波器
KALMAN_MAX_JUMP_PX = 120.0

# ── 显示 / 录制 ─────────────────────────────────────────────────────────────

SHOW_CENTER_POINT = True
WINDOW_TITLE = "YOLO + MultiTrack + Kinect"
DISPLAY_WIDTH = 640       # 预览窗口最大宽度（像素）
FONT_SIZE = 18
RECORD_PATH = None        # 录制 MP4 路径；None = 不录制
MAX_SECONDS = 0           # 最长运行秒数；0 = 直到按 q 退出
NO_DISPLAY = False        # True = 无 GUI 后台运行

# =============================================================================
# 程序实现（一般无需修改）
# =============================================================================

import sys
import os
from pathlib import Path

_ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(_ROOT / "lib"))
import emb_path  # noqa: F401
from emb_path import ROOT

import time

import cv2
import numpy as np
from PIL import Image, ImageDraw, ImageFont

from detect_kinect_live import TkLiveViewer, box_center, load_cjk_font, tkinter_available
from detect_video import open_video_writer
from kinect_utils import open_kinect
from business_track_manager import BusinessTrackManager
from yolo_multitrack import (
    YoloMultiTrackPipeline,
    box_display_label,
    filter_tracks_by_raw,
    format_track_log,
)


def get_default_config() -> dict:
    """返回 YOLO 2D 默认配置，供 3D 等调用方复用。"""
    return {
        "YOLO_MODEL": YOLO_MODEL,
        "YOLO_CONF": YOLO_CONF,
        "YOLO_IOU": YOLO_IOU,
        "YOLO_DEVICE": YOLO_DEVICE,
        "YOLO_IMGSZ": YOLO_IMGSZ,
        "TARGET_CLASSES": TARGET_CLASSES,
        "DEBUG_DETECT": DEBUG_DETECT,
        "DEBUG_DETECT_INTERVAL": DEBUG_DETECT_INTERVAL,
        "TRACKER": TRACKER,
        "DEEPSORT_MAX_AGE": DEEPSORT_MAX_AGE,
        "DEEPSORT_N_INIT": DEEPSORT_N_INIT,
        "DEEPSORT_MAX_IOU": DEEPSORT_MAX_IOU,
        "BYTETRACK_THRESH": BYTETRACK_THRESH,
        "BYTETRACK_BUFFER": BYTETRACK_BUFFER,
        "BYTETRACK_MATCH": BYTETRACK_MATCH,
        "USE_BUSINESS_ID": USE_BUSINESS_ID,
        "BUSINESS_MIN_HITS": BUSINESS_MIN_HITS,
        "BUSINESS_MIN_AREA": BUSINESS_MIN_AREA,
        "BUSINESS_MAX_TRACKS": BUSINESS_MAX_TRACKS,
        "BUSINESS_LOST_GRACE": BUSINESS_LOST_GRACE,
        "REQUIRE_RAW_DETECTION": REQUIRE_RAW_DETECTION,
        "RAW_MATCH_IOU": RAW_MATCH_IOU,
        "KALMAN_COAST_ON_EMPTY": KALMAN_COAST_ON_EMPTY,
        "KINECT_SERIAL": KINECT_SERIAL,
        "DEVICE_ID": DEVICE_ID,
        "CAMERA_FPS": CAMERA_FPS,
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
    }


def _parse_classes(text: str) -> list[str]:
    return [c.strip() for c in text.split(",") if c.strip()]


def draw_overlay(
    frame_rgb: Image.Image,
    boxes: list[dict],
    capture_fps: float,
    detect_fps: float,
    tracker_label: str,
    kalman_label: str,
    show_center: bool,
    font: ImageFont.FreeTypeFont | ImageFont.ImageFont,
) -> Image.Image:
    vis = frame_rgb.copy()
    draw = ImageDraw.Draw(vis)
    img_w, img_h = frame_rgb.size

    for box in boxes:
        x1, y1, x2, y2 = int(box["x1"]), int(box["y1"]), int(box["x2"]), int(box["y2"])
        draw.rectangle((x1, y1, x2, y2), outline=(0, 255, 0), width=3)
        label = box_display_label(box)
        draw.text((x1, max(0, y1 - 22)), label, fill=(0, 255, 0), font=font)

        if show_center:
            cx, cy = box_center(box)
            r = 6
            draw.ellipse((cx - r, cy - r, cx + r, cy + r), fill=(255, 255, 0), outline=(0, 255, 0), width=2)
            draw.line((cx - 10, cy, cx + 10, cy), fill=(0, 255, 0), width=2)
            draw.line((cx, cy - 10, cx, cy + 10), fill=(0, 255, 0), width=2)

    track_tag = tracker_label
    if kalman_label:
        track_tag = f"{track_tag}+{kalman_label}"
    status = f"cap {capture_fps:.1f} fps | yolo {detect_fps:.1f} fps | boxes {len(boxes)} ({track_tag})"
    draw.text((10, 8), status, fill=(255, 255, 0), font=font)
    draw.text((10, 32), "YOLO+MultiTrack | q: quit", fill=(200, 200, 200), font=font)
    return vis


def main() -> int:
    font = load_cjk_font(FONT_SIZE)
    target_classes = _parse_classes(TARGET_CLASSES)

    tracker_kwargs = {}
    if TRACKER.lower() == "deepsort":
        tracker_kwargs = {
            "max_age": DEEPSORT_MAX_AGE,
            "n_init": DEEPSORT_N_INIT,
            "max_iou_distance": DEEPSORT_MAX_IOU,
        }
    else:
        tracker_kwargs = {
            "track_thresh": BYTETRACK_THRESH,
            "track_buffer": BYTETRACK_BUFFER,
            "match_thresh": BYTETRACK_MATCH,
        }

    print(f"Loading YOLO model {YOLO_MODEL} ...")
    t0 = time.time()
    pipeline = YoloMultiTrackPipeline(
        model_path=YOLO_MODEL,
        tracker_kind=TRACKER,
        conf=YOLO_CONF,
        iou=YOLO_IOU,
        device=YOLO_DEVICE,
        target_classes=target_classes or None,
        fps=CAMERA_FPS,
        imgsz=YOLO_IMGSZ,
        tracker_kwargs=tracker_kwargs,
    )
    dummy = np.zeros((480, 640, 3), dtype=np.uint8)
    pipeline.process(dummy)
    print(f"Pipeline ready in {time.time() - t0:.1f}s, tracker={pipeline.tracker_label}")

    serial = None if DEVICE_ID >= 0 else KINECT_SERIAL
    print(f"Opening Kinect serial={KINECT_SERIAL} ...")
    k4a = open_kinect(serial=serial, device_id=DEVICE_ID, fps=CAMERA_FPS)
    print(
        f"Kinect opened: serial={k4a.serial}, yolo={YOLO_MODEL}, "
        f"tracker={pipeline.tracker_label}, classes={target_classes or 'all'}"
    )

    for _ in range(5):
        k4a.get_capture(timeout=1000)

    use_display = not NO_DISPLAY and tkinter_available()
    if not NO_DISPLAY and not use_display:
        print("Warning: no GUI available (DISPLAY missing?). Running headless.", file=sys.stderr)

    viewer = None
    if use_display:
        viewer = TkLiveViewer(WINDOW_TITLE, lambda: None, DISPLAY_WIDTH)

    record_path = Path(RECORD_PATH) if RECORD_PATH else None
    writer = None
    t_start = time.time()
    capture_count = 0
    t_fps = time.time()
    capture_fps = 0.0
    detect_fps = 0.0
    frame_interval = 1.0 / max(1, CAMERA_FPS)

    kalman_mgr = None
    kalman_label = ""
    if USE_KALMAN:
        from bbox_kalman import BBoxKalmanManager

        kalman_mgr = BBoxKalmanManager(
            predict_mode=KALMAN_PREDICT_MODE,
            manual_predict_time=KALMAN_MANUAL_TIME,
            max_jump_px=KALMAN_MAX_JUMP_PX,
            coast_timeout_sec=0.0 if not KALMAN_COAST_ON_EMPTY else 0.5,
        )
        kalman_label = kalman_mgr.label

    business_mgr = (
        BusinessTrackManager(
            min_hits=BUSINESS_MIN_HITS,
            min_area_px=BUSINESS_MIN_AREA,
            max_tracks=BUSINESS_MAX_TRACKS,
            lost_grace_frames=BUSINESS_LOST_GRACE,
        )
        if USE_BUSINESS_ID
        else None
    )
    last_debug_print = 0.0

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

            t_det = time.time()
            tracked_boxes, raw_boxes = pipeline.process(frame_bgr)
            detect_fps = 1.0 / max(1e-6, time.time() - t_det)

            img_h, img_w = frame_bgr.shape[:2]
            tracker_boxes = filter_tracks_by_raw(
                tracked_boxes,
                raw_boxes,
                min_iou=RAW_MATCH_IOU,
                require_raw=REQUIRE_RAW_DETECTION,
            )
            if business_mgr is not None:
                display_boxes = business_mgr.apply(tracker_boxes, img_w, img_h)
            else:
                display_boxes = tracker_boxes

            now = time.time()
            if DEBUG_DETECT and now - last_debug_print >= DEBUG_DETECT_INTERVAL:
                biz_log = format_track_log(display_boxes) if business_mgr else "off"
                print(
                    f"[yolo] raw={len(raw_boxes)} {format_track_log(raw_boxes)} | "
                    f"track={len(tracker_boxes)} {format_track_log(tracker_boxes)} | "
                    f"biz={len(display_boxes)} {biz_log}"
                )
                last_debug_print = now

            if kalman_mgr is not None and display_boxes:
                display_boxes = kalman_mgr.apply(display_boxes, img_w, img_h)
                kalman_label = kalman_mgr.label
            elif kalman_mgr is not None:
                kalman_mgr.reset([])
                display_boxes = []

            capture_count += 1
            dt = time.time() - t_fps
            if dt >= 1.0:
                capture_fps = capture_count / dt
                capture_count = 0
                t_fps = time.time()

            vis_rgb = draw_overlay(
                frame_rgb,
                display_boxes,
                capture_fps,
                detect_fps,
                pipeline.tracker_label,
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
        k4a.stop()
        if writer is not None:
            writer.release()
        if viewer is not None:
            viewer.close()

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
