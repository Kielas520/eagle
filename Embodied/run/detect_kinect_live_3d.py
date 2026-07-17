#!/usr/bin/env python3
"""Kinect 实时取流 + LocateAnything 2D 检测 + 深度反投影为相机系 XYZ。

直接运行：
    conda activate locateanything
    cd /home/qingyan/eagle/Embodied
    python run/detect_kinect_live_3d.py

ROS2 + RViz（Ubuntu 22.04 + Humble，base_Link 手眼 TF）：
    # 终端 1：RViz + 手眼 TF（见 Embodied/document/BRINGUP.md §4.6）
    source ~/eagle/ros_ws/setup_eagle_ros.sh
    ros2 launch eagle_bringup kinect_live_3d_viz.launch.py

    # 终端 2：感知节点
    conda activate locateanything
    source ~/eagle/ros_ws/setup_eagle_ros.sh
    cd ~/eagle/Embodied
    python run/detect_kinect_live_3d.py --ros

    # 终端 3（可选）：bash tool/mirror_real_to_sim.sh --mode joints

输出坐标为相机光学系（米）：+X 右、+Y 下、+Z 前（camera_color_optical_frame）。
RViz Fixed Frame = base_Link；详见 Embodied/document/ROS_DEPLOY.md
"""

# =============================================================================
# 用户配置 — 修改这里的参数，保存后直接 python run/detect_kinect_live_3d.py 启动
# =============================================================================

# 检测目标文字（自然语言描述，支持中文）
TEXT = "mouse"

# 检测模式：
#   "phrase"   — 多目标，Locate all instances
#   "single"   — 单目标，Locate a single instance
#   "category" — 类别名列表，TEXT 用逗号分隔，如 "cup,bottle"
MODE = "phrase"

# LocateAnything 模型目录（VLM_BACKEND=local 时使用）
MODEL_PATH = "/home/qingyan/eagle_models/LocateAnything-3B"

# VLM 推理后端："local" 本机 GPU | "remote" HTTP 服务（H100 等）
VLM_BACKEND = "local"

# 远程服务地址（VLM_BACKEND=remote 时生效）
VLM_SERVER_URL = "http://127.0.0.1:8765"
VLM_API_KEY = "95e4061b9f576f0b32238bb94bc06bfa"
VLM_TIMEOUT = 120.0

# Kinect 相机序列号（-1 表示不按序列号匹配，直接用 DEVICE_ID）
KINECT_SERIAL = "000030413612"

# Kinect 设备索引；-1 表示按 KINECT_SERIAL 自动查找
DEVICE_ID = -1

# Kinect 彩色流帧率，可选 5 / 15 / 30
CAMERA_FPS = 30

# True = 启动时 VLM 推理 1 次，之后只靠追踪器；按 i 可手动重新识别
INFER_ONCE = True

# 每 N 帧跑一次 VLM（INFER_ONCE=False 时生效）
INFER_EVERY = 5

# VLM 推理前缩放比例
INFER_SCALE = 0.6

# 中间帧追踪器：none | csrt | ostrack
TRACKER = "ostrack"

# OSTrack 配置（TRACKER="ostrack" 时生效）
OSTRACK_PATH = "~/OSTrack"
OSTRACK_CHECKPOINT = "/home/qingyan/OSTrack/output/checkpoints/train/ostrack/damo/cv_vitb_video-single-object-tracking_ostrack/pytorch_model.bin"
OSTRACK_CONFIG = "vitb_256_mae_ce_32x4_ep300"
OSTRACK_DEVICE = "cuda"

# 2D 卡尔曼前馈
USE_KALMAN = True
KALMAN_PREDICT_MODE = "manual"
KALMAN_MANUAL_TIME = 0.12
KALMAN_MAX_JUMP_PX = 120.0

# --- 深度 → 3D（相机系）---
# 有效深度范围（米）
DEPTH_MIN = 0.1
DEPTH_MAX = 5.0
# bbox ROI 缩放（0.05–1.0，越小越聚焦框中心）
DEPTH_ROI_SHRINK = 0.4
# 深度分位数（0–100，越小越取物体前表面）
DEPTH_PERCENTILE = 10.0
# XYZ 一阶低通平滑（0–1，越小越平滑）
XYZ_SMOOTH_ALPHA = 0.3
# True = 打印深度调试信息
DEBUG_DEPTH = False
# 控制台打印 XYZ 的最小间隔（秒）
XYZ_PRINT_INTERVAL = 1.0

# 是否在检测框中心画十字/圆点
SHOW_CENTER_POINT = True

# 预览窗口标题
WINDOW_TITLE = "LocateAnything + Kinect 3D"

# 预览窗口最大宽度（像素）
DISPLAY_WIDTH = 640

# 叠加文字字号
FONT_SIZE = 18

# 录制带框 MP4；None 表示不录制
RECORD_PATH = None

# 最长运行秒数；0 表示一直运行直到按 q 退出
MAX_SECONDS = 0

# True = 无窗口；False = tkinter 预览
NO_DISPLAY = False

# True = 打印模型内部耗时统计
VERBOSE_MODEL = False

# =============================================================================
# 程序实现（一般无需修改）
# =============================================================================

import argparse
import os
import sys
from pathlib import Path

_ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(_ROOT / "lib"))
import emb_path  # noqa: F401
from emb_path import ROOT

import time

import cv2
import numpy as np
from PIL import Image, ImageDraw, ImageFont

from detect_by_text import sanitize_boxes
from detect_kinect_live import (
    LiveInferenceThread,
    TkLiveViewer,
    box_center,
    create_tracker_manager,
    load_cjk_font,
    tkinter_available,
)
from detect_video import open_video_writer
from kinect_depth_utils import bbox_to_xyz_camera, get_color_intrinsics
from kinect_utils import open_kinect
from locateanything_worker import LocateAnythingWorker
from object_pose_algorithm import smooth_position


class XYZSmoother:
    """对每个目标维护平滑后的相机系 XYZ。"""

    def __init__(self, alpha: float) -> None:
        self.alpha = alpha
        self._prev: list[np.ndarray | None] = []

    def reset(self) -> None:
        self._prev = []

    def apply(self, xyz_list: list[tuple[float, float, float] | None]) -> list[tuple[float, float, float] | None]:
        if len(xyz_list) != len(self._prev):
            self._prev = [None] * len(xyz_list)

        out: list[tuple[float, float, float] | None] = []
        for i, xyz in enumerate(xyz_list):
            if xyz is None:
                out.append(None)
                continue
            cur = np.array(xyz, dtype=np.float64)
            prev = self._prev[i]
            sm = smooth_position(cur, prev, self.alpha)
            self._prev[i] = sm
            out.append((float(sm[0]), float(sm[1]), float(sm[2])))
        return out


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

    for i, box in enumerate(sanitize_boxes(boxes, img_w, img_h)):
        x1, y1, x2, y2 = int(box["x1"]), int(box["y1"]), int(box["x2"]), int(box["y2"])
        draw.rectangle((x1, y1, x2, y2), outline=(0, 255, 0), width=3)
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

    for pt in points:
        px, py = int(pt["x"]), int(pt["y"])
        draw.ellipse((px - 6, py - 6, px + 6, py + 6), fill=(255, 0, 0), outline=(255, 255, 255))

    track_tag = tracker_label if tracking else "reuse"
    if kalman_label:
        track_tag = f"{track_tag}+{kalman_label}"
    status = f"cap {capture_fps:.1f} fps | infer {infer_fps:.1f} fps | boxes {len(boxes)} ({track_tag})"
    draw.text((10, 8), status, fill=(255, 255, 0), font=font)
    draw.text((10, 32), "camera frame XYZ (m) | q: quit  i: infer now", fill=(200, 200, 200), font=font)
    return vis


def format_xyz_log(boxes: list[dict], xyz_list: list[tuple[float, float, float] | None]) -> str:
    parts = []
    for i, (box, xyz) in enumerate(zip(boxes, xyz_list)):
        if xyz is None:
            parts.append(f"#{i + 1} n/a")
            continue
        x, y, z = xyz
        cx, cy = box_center(box)
        parts.append(f"#{i + 1} ({x:.3f},{y:.3f},{z:.3f}) @({cx:.0f},{cy:.0f})")
    return " | ".join(parts) if parts else "no boxes"


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Kinect + LocateAnything 3D 实时检测")
    parser.add_argument(
        "--ros",
        action="store_true",
        help="启用 ROS2 发布（/eagle/object_pose、/eagle/debug_image、TF）",
    )
    parser.add_argument(
        "--ros-frame",
        default="camera_color_optical_frame",
        help="3D 位姿 frame_id（默认 camera_color_optical_frame）",
    )
    return parser.parse_args()


def main() -> int:
    args = parse_args()

    if INFER_EVERY < 1:
        print("INFER_EVERY 必须 >= 1", file=sys.stderr)
        return 1

    ros_pub = None
    tf_to_base = None
    if args.ros:
        from ros_publisher import EagleRosPublisher, is_ros_available
        from tf_frame_xyz import CamToBaseTransformer

        if not is_ros_available():
            print(
                "Error: --ros 需要 ROS2 Humble 环境。\n"
                "  source /opt/ros/humble/setup.bash\n"
                "  source ~/eagle/ros_ws/install/setup.bash",
                file=sys.stderr,
            )
            return 1
        ros_pub = EagleRosPublisher(TEXT, frame_id=args.ros_frame)
        tf_to_base = CamToBaseTransformer(ros_pub._node, target_frame="base_Link")
        print("ROS2 发布已启用，RViz Fixed Frame 请设为 base_Link（kinect_live_3d_viz.launch.py）")
        print("控制台 [xyz] 会经手眼 TF 转到 base_Link（需 viz/static TF 在跑）")

    font = load_cjk_font(FONT_SIZE)

    if VLM_BACKEND == "remote":
        from locateanything_client import LocateAnythingRemoteClient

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
                "  SSH 隧道: ssh -p 42150 -L 8765:127.0.0.1:8765 linzelong@111.4.242.8 -N",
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
    print(f"Opening Kinect (color+depth) serial={KINECT_SERIAL} ...")
    k4a = open_kinect(serial=serial, device_id=DEVICE_ID, fps=CAMERA_FPS, depth=True)
    fx, fy, cx, cy = get_color_intrinsics(k4a)
    print(
        f"Kinect opened: serial={k4a.serial}, query={TEXT!r}, "
        f"camera={CAMERA_FPS} fps, mode={MODE}, depth=ON, "
        f"infer={'once (i=redo)' if INFER_ONCE else f'every {INFER_EVERY} frame(s)'}, "
        f"vlm={VLM_BACKEND}, tracker={TRACKER}"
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
        from bbox_kalman import BBoxKalmanManager

        kalman_mgr = BBoxKalmanManager(
            predict_mode=KALMAN_PREDICT_MODE,
            manual_predict_time=KALMAN_MANUAL_TIME,
            max_jump_px=KALMAN_MAX_JUMP_PX,
        )
        kalman_label = kalman_mgr.label

    xyz_smoother = XYZSmoother(XYZ_SMOOTH_ALPHA)
    last_infer_count = 0
    display_points: list[dict] = []
    display_xyz: list[tuple[float, float, float] | None] = []
    last_xyz_print = 0.0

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
            infer_thread.submit(frame_rgb)

            det_boxes, det_points, infer_fps, _, infer_count = infer_thread.snapshot()

            if infer_count > last_infer_count:
                if det_boxes and tracker_mgr is not None:
                    tracker_mgr.reset(frame_bgr, det_boxes)
                display_points = det_points
                xyz_smoother.reset()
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

            raw_xyz = compute_boxes_xyz(display_boxes, depth_mm, fx, fy, cx, cy)
            display_xyz = xyz_smoother.apply(raw_xyz)

            now = time.time()
            if display_boxes and now - last_xyz_print >= XYZ_PRINT_INTERVAL:
                base_xyz = tf_to_base.transform_xyz(display_xyz) if tf_to_base else None
                if base_xyz is not None:
                    print(f"[xyz {tf_to_base.target_frame}] {format_xyz_log(display_boxes, base_xyz)}")
                else:
                    print(f"[xyz cam] {format_xyz_log(display_boxes, display_xyz)}")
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
        infer_thread.stop()
        infer_thread.join(timeout=60.0)
        if hasattr(worker, "close"):
            worker.close()
        k4a.stop()
        if writer is not None:
            writer.release()
        if viewer is not None:
            viewer.close()
        if ros_pub is not None:
            ros_pub.close()

    print(f"Stopped. Total inferences: {infer_thread.infer_count}")
    if record_path:
        print(f"Recording saved: {record_path}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
