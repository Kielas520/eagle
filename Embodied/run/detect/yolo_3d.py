#!/usr/bin/env python3
"""Kinect 实时取流 + YOLO 检测 + DeepSORT/ByteTrack + 深度反投影 3D。

与 detect_kinect_live_3d.py（LocateAnything + OSTrack）并行，不修改原管线。

直接运行：
    conda activate locateanything
    cd /home/qingyan/eagle/Embodied
    python run/detect_kinect_live_yolo_3d.py

ROS2 + RViz（Ubuntu 22.04 + Humble，base_Link 手眼 TF）：
    # 终端 1：RViz + 手眼 TF（自动加载最新 calibration JSON）
    source /opt/ros/humble/setup.bash
    ros2 launch eagle_bringup kinect_live_3d_viz.launch.py

    # 终端 2：感知节点（发布 /eagle/object_pose 等）
    conda activate locateanything
    source /opt/ros/humble/setup.bash
    cd ~/eagle/Embodied
    python run/detect_kinect_live_yolo_3d.py --ros

    # 终端 3（可选）：真机 URDF 进 RViz
    bash tool/mirror_real_to_sim.sh --mode joints

    完整说明 → Embodied/document/BRINGUP.md §4.6、TRON_HANDEYE_BRINGUP.md §4.9

输出坐标为相机光学系（米）：+X 右、+Y 下、+Z 前（camera_color_optical_frame）。
RViz Fixed Frame = base_Link；物体 Marker 与相机视锥经手眼 TF 显示在机器人基座系。
"""

import os
from pathlib import Path

# =============================================================================
# 用户配置 — 修改这里的参数，保存后直接 python run/detect_kinect_live_yolo_3d.py 启动
# =============================================================================
#
# 流水线（每帧）：
#   Kinect 彩色+深度 → YOLO 检测 → ByteTrack/DeepSORT → 卡尔曼前馈(可选)
#   → 深度反投影 XYZ → tkinter 预览 / ROS 发布
#
# ── 权重 / 模型路径 ─────────────────────────────────────────────────────────
#
# 【YOLO 检测权重】YOLO_MODEL
#   推荐目录（与 LocateAnything 同级）：eagle_models/yolo/
#   支持三种写法（Ultralytics 按序解析）：
#     1) 绝对路径（推荐）  eagle_models/yolo/yolov8n.pt
#     2) 相对 Embodied/    models/yolo/yolov8n.pt
#     3) 官方短名（首次自动下载）  yolov8n.pt
#   自动下载缓存：Embodied/weights/ 或 ~/.config/Ultralytics/settings.yaml
#   手动下载：python shell/download_yolo_weights.py yolov8n.pt
#
# 【DeepSORT ReID】无需配置，随 deep-sort-realtime pip 包安装
# 【ByteTrack】无权重文件
# 【Kinect 深度内参】无需配置，启动时自动读取 fx/fy/cx/cy
#
# ── YOLO 检测 ───────────────────────────────────────────────────────────────

# YOLO 权重路径（见上方说明）；小物体漏检可换 yolov8s.pt
YOLO_MODEL = os.environ.get("YOLO_MODEL", str(Path.home() / "eagle" / "eagle_models" / "yolo" / "yolov8s.pt"))

# 检测置信度阈值；越高误检越少、漏检越多。鼠标等小目标建议 0.10–0.20
YOLO_CONF = 0.10
# NMS IoU 阈值；同类重叠框合并灵敏度
YOLO_IOU = 0.45
# 推理设备："cuda" | "cpu" | "0" | ""（空 = 自动）
YOLO_DEVICE = "cuda"
# 推理输入边长；Kinect 720P 宽 1280，设 1280 避免缩到 640 后小目标消失
YOLO_IMGSZ = 1280

# COCO 类别名过滤，逗号分隔、不区分大小写；空字符串 = 检测全部 80 类
# COCO 第 64 类为 computer mouse（见 https://docs.ultralytics.com/datasets/detect/coco/）
# 排查时可设 "" 看能否检到 cup/keyboard 等，确认管线正常后再改回 "mouse"
TARGET_CLASSES = "mouse"

# True = 每秒打印检测/跟踪调试行（含 track id）
DEBUG_DETECT = True
# 调试行最小打印间隔（秒）
DEBUG_DETECT_INTERVAL = 1.0
# 调试行示例：
#   [yolo] raw=2 [...] | track=2 [id=5:mouse,...] | biz=2 [#1(tid=5):mouse, #2(tid=9):mouse]
#   [xyz cam] #1 (0.09,-0.02,0.63) @(743,342) | #2 (...)

# ── 多目标跟踪器 ────────────────────────────────────────────────────────────
#
# 启动时静止物体 track_id 跳变，通常是 YOLO 前几帧间歇漏检 → 轨迹被删 → 重检分配新 ID。
# 优先调：REQUIRE_RAW_DETECTION=False、BYTETRACK_BUFFER 加大、BUSINESS_LOST_GRACE 加大。

# 跟踪器："bytetrack"（快，纯 IoU 关联，静止单目标推荐）
#         "deepsort"（慢，含 ReID 外观特征，外观相似多目标时 ID 更稳；需 setuptools<82）
TRACKER = "bytetrack"

# ── DeepSORT 参数（TRACKER="deepsort" 时生效，映射 supervision/deep_sort_realtime）──

# max_age：轨迹连续多少帧未匹配到检测后删除（30fps 下 30≈1s；越大越能扛短暂漏检，但幽灵框残留更久）
DEEPSORT_MAX_AGE = 60
# n_init：需连续匹配多少帧才将轨迹标为「已确认」并输出（越大越抗单帧误检，但启动显示越慢）
DEEPSORT_N_INIT = 3
# max_iou_distance：检测与轨迹的最大 IoU 距离 = 1-IoU，0.7 即 IoU≥0.3 可匹配（越大框偏移容忍越高）
DEEPSORT_MAX_IOU = 0.7

# ── ByteTrack 参数（TRACKER="bytetrack" 时生效，映射 supervision.ByteTrack）────

# track_activation_threshold：新建轨迹的最低检测置信度（应 ≤ YOLO_CONF；过高会晚建轨，过低易误检新 ID）
BYTETRACK_THRESH = 0.12
# lost_track_buffer：轨迹丢失后保留多少帧等待重新关联（30fps 下 90≈3s；静止物体漏检后更易复用原 track_id）
BYTETRACK_BUFFER = 90
# minimum_matching_threshold：检测框与轨迹框的最小 IoU 匹配阈值（越高越严，框抖动大时可略降到 0.75–0.80）
BYTETRACK_MATCH = 0.80

# ── 业务 ID（按进入视野顺序 1/2/…，过滤幽灵轨迹）────────────────────────────

USE_BUSINESS_ID = True
# 连续命中帧数，达到后才分配业务 #1/#2（抑制单帧误检；2–3 适合静止目标，5+ 适合传送带）
BUSINESS_MIN_HITS = 2
# 最小框面积（像素²），过小框视为噪声
BUSINESS_MIN_AREA = 200
# 最大业务目标数；传送带两只鼠设 2；0 = 不限制
BUSINESS_MAX_TRACKS = 0
# track_id 短暂丢失后，业务表保留映射多少帧（与 BYTETRACK_BUFFER 同量级，避免 ID 跳变后 #1 被清空重分）
BUSINESS_LOST_GRACE = 90

# ── 离开视野 / 框残留 ───────────────────────────────────────────────────────

# True = 当前帧 YOLO 无任何检测时立即清空轨迹（物体出画快，但启动/漏检时易丢 track_id）
# False = 允许跟踪器在 YOLO 短暂漏检时沿用上一帧轨迹（静止物体启动 ID 更稳；真出画会多留几帧框）
REQUIRE_RAW_DETECTION = False
# 轨迹框须与当前帧 raw 检测 IoU >= 此值才保留（过滤跟踪器幽灵框；框抖动大时可降到 0.03）
RAW_MATCH_IOU = 0.05
# False = 无目标时卡尔曼不复用旧框滑行
KALMAN_COAST_ON_EMPTY = False

# ── Kinect 相机 ─────────────────────────────────────────────────────────────

# 设备序列号；DEVICE_ID >= 0 时本项忽略
KINECT_SERIAL = "000008613612"
# 设备索引；-1 = 按 KINECT_SERIAL 查找，>= 0 = 直接用该索引
DEVICE_ID = -1
# 彩色+深度流帧率：5 | 15 | 30
CAMERA_FPS = 30

# ── 2D 卡尔曼前馈（可选，仅影响预览/显示框位置，不改检测逻辑）──────────────

USE_KALMAN = True
# 预测模式：none | manual | auto | hybrid
KALMAN_PREDICT_MODE = "manual"
# 固定提前量（秒）；YOLO 管线延迟低，建议 0.05–0.12
KALMAN_MANUAL_TIME = 0.08
# 观测中心跳变超过该像素时重建滤波器（防目标切换时拖影）
KALMAN_MAX_JUMP_PX = 120.0

# ── 深度 → 3D（相机光学系，单位米）────────────────────────────────────────

# 有效深度范围；过近/过远深度像素会被丢弃
DEPTH_MIN = 0.1
DEPTH_MAX = 5.0
# bbox 内缩比例 0.05–1.0；越小越只取框中心附近深度（减少背景混入）
DEPTH_ROI_SHRINK = 0.4
# 深度分位数 0–100；越小越偏向物体前表面（如 10 = 取 ROI 内 10% 分位）
DEPTH_PERCENTILE = 10.0
# XYZ 一阶低通平滑 0–1；越小越平滑、延迟越大
XYZ_SMOOTH_ALPHA = 0.3
# True = 打印每框深度采样细节（排查 cam XYZ: n/a）
DEBUG_DEPTH = False
# 控制台打印 XYZ 的最小间隔（秒）；--ros 时优先打印 base_Link（需手眼 TF）
XYZ_PRINT_INTERVAL = 1.0

# ── 显示 / 录制 / ROS ───────────────────────────────────────────────────────

# 是否在检测框中心画十字/圆点
SHOW_CENTER_POINT = True
# 预览窗口标题
WINDOW_TITLE = "YOLO + MultiTrack + Kinect 3D"
# 预览窗口最大宽度（像素），缩小可减轻 GUI 负担
DISPLAY_WIDTH = 640
# 叠加文字字号（框标签 #1 mouse、XYZ 等）
FONT_SIZE = 18
# 录制带框 MP4 路径；None = 不录制
RECORD_PATH = None
# 最长运行秒数；0 = 一直运行直到按 q 退出
MAX_SECONDS = 0
# True = 无窗口（仅 ROS/录制）；False = tkinter 预览
NO_DISPLAY = False
# --ros 时发布 /eagle/object_pose、/eagle/debug_image；RViz Fixed Frame = base_Link

# =============================================================================
# 程序实现（一般无需修改）
# =============================================================================

import argparse
import sys
import os
from pathlib import Path

_ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(_ROOT / "lib"))
import lib.emb_path  # noqa: F401
from lib.emb_path import ROOT

import time

import cv2
import numpy as np
from PIL import Image, ImageDraw, ImageFont

from tool.detect.detect_by_text import sanitize_boxes
from run.detect.vlm_2d import TkLiveViewer, box_center, load_cjk_font, tkinter_available
from lib.vision.business import BusinessTrackManager, BusinessXYZSmoother
from run.detect.vlm_3d import XYZSmoother
from tool.detect.detect_video import open_video_writer
from lib.camera.depth import bbox_to_xyz_camera, get_color_intrinsics
from lib.camera.kinect import open_kinect
from lib.vision.yolo import (
    YoloMultiTrackPipeline,
    box_display_label,
    filter_tracks_by_raw,
    format_track_log,
    format_track_xyz_log,
)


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
    tf_to_base = None
    if args.ros:
        from lib.robot.ros_pub import EagleRosPublisher, is_ros_available
        from lib.robot.tf import CamToBaseTransformer

        if not is_ros_available():
            print("Error: --ros 需要 ROS2 Humble 环境。", file=sys.stderr)
            return 1
        ros_pub = EagleRosPublisher(ros_label, frame_id=args.ros_frame)
        tf_to_base = CamToBaseTransformer(ros_pub._node, target_frame="base_Link")
        print("ROS2 发布已启用，RViz Fixed Frame 请设为 base_Link（kinect_live_3d_viz.launch.py）")
        print("控制台 [xyz] 会经手眼 TF 转到 base_Link（需 viz/static TF 在跑）")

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
        from lib.vision.kalman import BBoxKalmanManager

        kalman_mgr = BBoxKalmanManager(
            predict_mode=KALMAN_PREDICT_MODE,
            manual_predict_time=KALMAN_MANUAL_TIME,
            max_jump_px=KALMAN_MAX_JUMP_PX,
            coast_timeout_sec=0.0 if not KALMAN_COAST_ON_EMPTY else 0.5,
        )
        kalman_label = kalman_mgr.label

    xyz_smoother = (
        BusinessXYZSmoother(XYZ_SMOOTH_ALPHA)
        if USE_BUSINESS_ID
        else XYZSmoother(XYZ_SMOOTH_ALPHA)
    )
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

            raw_xyz = compute_boxes_xyz(display_boxes, depth_mm, fx, fy, cx, cy)
            if USE_BUSINESS_ID and isinstance(xyz_smoother, BusinessXYZSmoother):
                display_xyz = xyz_smoother.apply(display_boxes, raw_xyz)
            else:
                display_xyz = xyz_smoother.apply(raw_xyz)

            now = time.time()
            if display_boxes and now - last_xyz_print >= XYZ_PRINT_INTERVAL:
                base_xyz = tf_to_base.transform_xyz(display_xyz) if tf_to_base else None
                if base_xyz is not None:
                    print(
                        f"[xyz {tf_to_base.target_frame}] "
                        f"{format_track_xyz_log(display_boxes, base_xyz, box_center)}"
                    )
                else:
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
