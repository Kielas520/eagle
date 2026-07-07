#!/usr/bin/env python3
"""Kinect 实时取流 + YOLO 检测 + DeepSORT/ByteTrack + 深度反投影 3D。

与 detect_kinect_live_3d.py（LocateAnything + OSTrack）并行，不修改原管线。

直接运行：
    conda activate locateanything
    cd /home/bbncf305/eagle/Embodied
    python detect_kinect_live_yolo_3d.py

ROS2 + RViz：
    source ~/eagle/ros_ws/setup_eagle_ros.sh
    ros2 launch eagle_bringup kinect_live_3d_viz.launch.py
    python detect_kinect_live_yolo_3d.py --ros

输出坐标为相机光学系（米）：+X 右、+Y 下、+Z 前（camera_color_optical_frame）。
"""

# =============================================================================
# 用户配置 — 修改这里的参数，保存后直接 python detect_kinect_live_yolo_3d.py 启动
# =============================================================================
#
# ── 权重 / 模型路径说明 ─────────────────────────────────────────────────────
#
# 【YOLO 检测权重】参数 YOLO_MODEL
#   推荐目录：/home/bbncf305/models/yolo/
#   写法与缓存规则同 detect_kinect_live_yolo.py 顶部注释。
#   常用官方权重：yolov8n.pt（最快）/ yolov8s.pt / yolov8m.pt（更准更慢）
#   自训练：将训练得到的 best.pt 放到 models/yolo/ 并设绝对路径。
#
# 【DeepSORT ReID】/ 【ByteTrack】路径说明同 2D 脚本，无需额外配置。
#
# 【深度内参】无需配置路径；启动时从 Kinect 设备自动读取 fx/fy/cx/cy。
#
# ── YOLO 检测 ───────────────────────────────────────────────────────────────

YOLO_MODEL = "/home/bbncf305/models/yolo/yolov8n.pt"
# 小物体（鼠标）可换更大权重：yolov8s.pt

YOLO_CONF = 0.15
YOLO_IOU = 0.45
YOLO_DEVICE = "cuda"
# Kinect 720P 宽度 1280；设 1280 避免默认 640 缩图后小目标消失
YOLO_IMGSZ = 1280

# COCO 第 64 类就是 computer mouse；空字符串 = 不过滤，便于调试
TARGET_CLASSES = "mouse"

# True = 每秒打印 raw/track 框数与类别（排查「识别不到」）
DEBUG_DETECT = True
DEBUG_DETECT_INTERVAL = 1.0

# ── 多目标跟踪器 ────────────────────────────────────────────────────────────

TRACKER = "bytetrack"

DEEPSORT_MAX_AGE = 30
DEEPSORT_N_INIT = 3
DEEPSORT_MAX_IOU = 0.7

BYTETRACK_THRESH = 0.2
BYTETRACK_BUFFER = 30
BYTETRACK_MATCH = 0.8

# ── Kinect 相机 ─────────────────────────────────────────────────────────────

KINECT_SERIAL = "000030413612"
DEVICE_ID = -1
CAMERA_FPS = 30

# ── 2D 卡尔曼前馈 ───────────────────────────────────────────────────────────

USE_KALMAN = True
KALMAN_PREDICT_MODE = "manual"
KALMAN_MANUAL_TIME = 0.08
KALMAN_MAX_JUMP_PX = 120.0

# ── 深度 → 3D（相机系，米）────────────────────────────────────────────────

DEPTH_MIN = 0.1             # 有效深度下限（米），过近噪声大
DEPTH_MAX = 5.0             # 有效深度上限（米）
DEPTH_ROI_SHRINK = 0.4      # bbox 内缩比例 0.05–1.0，越小越取框中心区域
DEPTH_PERCENTILE = 10.0     # 深度分位数 0–100，越小越取物体前表面
XYZ_SMOOTH_ALPHA = 0.3      # XYZ 一阶低通 0–1，越小越平滑
DEBUG_DEPTH = False         # True = 打印深度采样调试信息
XYZ_PRINT_INTERVAL = 1.0    # 控制台打印 XYZ 的最小间隔（秒）

# ── 显示 / 录制 ─────────────────────────────────────────────────────────────

SHOW_CENTER_POINT = True
WINDOW_TITLE = "YOLO + MultiTrack + Kinect 3D"
DISPLAY_WIDTH = 640
FONT_SIZE = 18
RECORD_PATH = None
MAX_SECONDS = 0
NO_DISPLAY = False

# =============================================================================
# 程序实现（一般无需修改）
# =============================================================================

import argparse
import sys
import time
from pathlib import Path

import cv2
import numpy as np
from PIL import Image, ImageDraw, ImageFont

from detect_by_text import sanitize_boxes
from detect_kinect_live import TkLiveViewer, box_center, load_cjk_font, tkinter_available
from detect_kinect_live_3d import XYZSmoother
from detect_video import open_video_writer
from kinect_depth_utils import bbox_to_xyz_camera, get_color_intrinsics
from kinect_utils import open_kinect
from yolo_multitrack import YoloMultiTrackPipeline, box_display_label, format_track_log, format_track_xyz_log


def _parse_classes(text: str) -> list[str]:
    return [c.strip() for c in text.split(",") if c.strip()]


def compute_boxes_xyz(
    boxes: list[dict],
    depth_mm: np.ndarray | None,
    fx: float,
    fy: float,
    cx: float,
    cy: float,
) -> list[tuple[float, float, float] | None]:
    xyz_list: list[tuple[float, float, float] | None] = []
    for box in boxes:
        xyz = bbox_to_xyz_camera(
            box,
            depth_mm,
            fx,
            fy,
            cx,
            cy,
            depth_min=DEPTH_MIN,
            depth_max=DEPTH_MAX,
            roi_shrink=DEPTH_ROI_SHRINK,
            depth_percentile=DEPTH_PERCENTILE,
            debug=DEBUG_DEPTH,
        )
        xyz_list.append(xyz)
    return xyz_list


def draw_overlay_3d(
    frame_rgb: Image.Image,
    boxes: list[dict],
    xyz_list: list[tuple[float, float, float] | None],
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

    for i, box in enumerate(sanitize_boxes(boxes, img_w, img_h)):
        x1, y1, x2, y2 = int(box["x1"]), int(box["y1"]), int(box["x2"]), int(box["y2"])
        draw.rectangle((x1, y1, x2, y2), outline=(0, 255, 0), width=3)
        tid = box.get("track_id")
        label = box_display_label(box)
        draw.text((x1, max(0, y1 - 22)), label, fill=(0, 255, 0), font=font)

        xyz = xyz_list[i] if i < len(xyz_list) else None
        if xyz is not None:
            xs, ys, zs = xyz
            draw.text(
                (x1, min(img_h - 20, y2 + 4)),
                f"cam XYZ(m): {xs:.3f}, {ys:.3f}, {zs:.3f}",
                fill=(0, 255, 255),
                font=font,
            )
        else:
            draw.text((x1, min(img_h - 20, y2 + 4)), "cam XYZ: n/a", fill=(255, 128, 0), font=font)

        if show_center:
            cx_px, cy_px = box_center(box)
            r = 6
            draw.ellipse((cx_px - r, cy_px - r, cx_px + r, cy_px + r), fill=(255, 255, 0), outline=(0, 255, 0), width=2)
            draw.line((cx_px - 10, cy_px, cx_px + 10, cy_px), fill=(0, 255, 0), width=2)
            draw.line((cx_px, cy_px - 10, cx_px, cy_px + 10), fill=(0, 255, 0), width=2)

    track_tag = tracker_label
    if kalman_label:
        track_tag = f"{track_tag}+{kalman_label}"
    status = f"cap {capture_fps:.1f} fps | yolo {detect_fps:.1f} fps | boxes {len(boxes)} ({track_tag})"
    draw.text((10, 8), status, fill=(255, 255, 0), font=font)
    draw.text((10, 32), "YOLO+MultiTrack 3D | q: quit", fill=(200, 200, 200), font=font)
    return vis


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Kinect + YOLO + MultiTrack 3D")
    parser.add_argument("--ros", action="store_true", help="启用 ROS2 发布")
    parser.add_argument("--ros-frame", default="camera_color_optical_frame")
    return parser.parse_args()


def main() -> int:
    args = parse_args()
    font = load_cjk_font(FONT_SIZE)
    target_classes = _parse_classes(TARGET_CLASSES)
    ros_label = target_classes[0] if len(target_classes) == 1 else "yolo_object"

    ros_pub = None
    if args.ros:
        from ros_publisher import EagleRosPublisher, is_ros_available

        if not is_ros_available():
            print("Error: --ros 需要 ROS2 Humble 环境。", file=sys.stderr)
            return 1
        ros_pub = EagleRosPublisher(ros_label, frame_id=args.ros_frame)
        print("ROS2 发布已启用，RViz Fixed Frame 请设为 world（由 launch 自动配置）")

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
    print(f"Opening Kinect (color+depth) serial={KINECT_SERIAL} ...")
    k4a = open_kinect(serial=serial, device_id=DEVICE_ID, fps=CAMERA_FPS, depth=True)
    fx, fy, cx, cy = get_color_intrinsics(k4a)
    print(
        f"Kinect opened: serial={k4a.serial}, yolo={YOLO_MODEL}, "
        f"tracker={pipeline.tracker_label}, classes={target_classes or 'all'}"
    )
    print(f"Color intrinsics: fx={fx:.2f}, fy={fy:.2f}, cx={cx:.2f}, cy={cy:.2f}")

    warmed = False
    for _ in range(8):
        cap = k4a.get_capture(timeout=1000)
        if cap is not None and cap.color is not None:
            if ros_pub is not None and not warmed:
                h, w = cap.color.shape[:2]
                ros_pub.set_intrinsics(fx, fy, cx, cy, w, h)
                warmed = True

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
        )
        kalman_label = kalman_mgr.label

    xyz_smoother = XYZSmoother(XYZ_SMOOTH_ALPHA)
    last_xyz_print = 0.0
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

            depth_mm = capture.transformed_depth
            frame_bgr = cv2.cvtColor(capture.color, cv2.COLOR_BGRA2BGR)
            frame_rgb = Image.fromarray(cv2.cvtColor(frame_bgr, cv2.COLOR_BGR2RGB))

            t_det = time.time()
            tracked_boxes, raw_boxes = pipeline.process(frame_bgr)
            detect_fps = 1.0 / max(1e-6, time.time() - t_det)

            now = time.time()
            if DEBUG_DETECT and now - last_debug_print >= DEBUG_DETECT_INTERVAL:
                print(
                    f"[yolo] raw={len(raw_boxes)} {format_track_log(raw_boxes)} | "
                    f"track={len(tracked_boxes)} {format_track_log(tracked_boxes)} | "
                    f"filter={target_classes or 'all'}"
                )
                last_debug_print = now

            img_h, img_w = frame_bgr.shape[:2]
            if kalman_mgr is not None and tracked_boxes:
                display_boxes = kalman_mgr.apply(tracked_boxes, img_w, img_h)
                kalman_label = kalman_mgr.label
            else:
                display_boxes = tracked_boxes
                if kalman_mgr is not None and not tracked_boxes:
                    display_boxes = kalman_mgr.apply([], img_w, img_h)

            raw_xyz = compute_boxes_xyz(display_boxes, depth_mm, fx, fy, cx, cy)
            display_xyz = xyz_smoother.apply(raw_xyz)

            now = time.time()
            if display_boxes and now - last_xyz_print >= XYZ_PRINT_INTERVAL:
                print(f"[xyz cam] {format_track_xyz_log(display_boxes, display_xyz, box_center)}")
                last_xyz_print = now

            capture_count += 1
            dt = time.time() - t_fps
            if dt >= 1.0:
                capture_fps = capture_count / dt
                capture_count = 0
                t_fps = time.time()

            vis_rgb = draw_overlay_3d(
                frame_rgb,
                display_boxes,
                display_xyz,
                capture_fps,
                detect_fps,
                pipeline.tracker_label,
                kalman_label if USE_KALMAN else "",
                SHOW_CENTER_POINT,
                font,
            )
            vis_bgr = cv2.cvtColor(np.array(vis_rgb), cv2.COLOR_RGB2BGR)

            if ros_pub is not None:
                ros_pub.publish(vis_rgb, display_boxes, display_xyz)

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
        if ros_pub is not None:
            ros_pub.close()

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
