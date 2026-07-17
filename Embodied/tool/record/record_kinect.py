#!/usr/bin/env python3
"""Kinect 彩色视频录制。

直接运行：
    conda activate locateanything
    cd /home/qingyan/eagle/Embodied
    python tool/record_kinect.py

录完可用于 tool/detect_video.py 离线检测：
    python tool/detect_video.py --video examples/kinect_xxx.mp4 --text 鼠标 --infer-every 3
"""

# =============================================================================
# 用户配置
# =============================================================================

# Kinect 相机序列号
KINECT_SERIAL = "000030413612"

# 设备索引；-1 表示按 KINECT_SERIAL 自动查找
DEVICE_ID = -1

# 彩色流帧率：5 / 15 / 30（720P 下 30fps 实测约 29.9fps）
CAMERA_FPS = 30

# 录制时长（秒）；0 表示一直录到按 q 或关闭窗口
RECORD_SECONDS = 30

# 输出目录（相对 Embodied/ 或绝对路径）
OUTPUT_DIR = "examples"

# 输出文件名；None 则自动生成 kinect_YYYYMMDD_HHMMSS.mp4
OUTPUT_NAME = None

# 是否弹出实时预览窗口
SHOW_PREVIEW = True

# 预览窗口最大宽度（像素）
DISPLAY_WIDTH = 960

# 是否保存第一帧预览图（与 MP4 同名的 .jpg）
SAVE_PREVIEW_JPG = True

# =============================================================================
# 程序实现
# =============================================================================

import os
import sys
from pathlib import Path

_ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(_ROOT / "lib"))
import lib.emb_path  # noqa: F401
from lib.emb_path import ROOT

import time
import tkinter as tk
from datetime import datetime

import cv2
import numpy as np
from PIL import Image, ImageTk

from tool.detect.detect_video import open_video_writer
from lib.camera.kinect import open_kinect

SCRIPT_DIR = ROOT


def tkinter_available() -> bool:
    if not os.environ.get("DISPLAY"):
        return False
    try:
        root = tk.Tk()
        root.destroy()
        return True
    except tk.TclError:
        return False


class PreviewWindow:
    def __init__(self, title: str, display_width: int):
        self.root = tk.Tk()
        self.root.title(title)
        self.root.protocol("WM_DELETE_WINDOW", self.request_quit)
        self._photo = None
        self._quit = False
        self.display_width = display_width
        self.label = tk.Label(self.root)
        self.label.pack()
        self.status = tk.Label(self.root, text="", fg="gray")
        self.status.pack(pady=4)
        self.root.bind("<KeyPress-q>", lambda _e: self.request_quit())
        self.root.bind("<KeyPress-Q>", lambda _e: self.request_quit())
        self.root.bind("<Escape>", lambda _e: self.request_quit())

    def request_quit(self) -> None:
        self._quit = True

    def should_quit(self) -> bool:
        return self._quit

    def show(self, frame_bgr: np.ndarray, elapsed: float, frames: int, fps: float) -> None:
        rgb = cv2.cvtColor(frame_bgr, cv2.COLOR_BGR2RGB)
        img = Image.fromarray(rgb)
        if img.width > self.display_width:
            scale = self.display_width / img.width
            nh = max(1, int(img.height * scale))
            img = img.resize((self.display_width, nh), Image.BILINEAR)
        self._photo = ImageTk.PhotoImage(img)
        self.label.configure(image=self._photo)
        self.status.configure(text=f"REC {elapsed:.1f}s | {frames} frames | {fps:.1f} fps | q: stop")
        self.root.update_idletasks()
        self.root.update()

    def close(self) -> None:
        self.root.destroy()


def draw_rec_badge(frame_bgr: np.ndarray) -> np.ndarray:
    vis = frame_bgr.copy()
    cv2.circle(vis, (24, 24), 8, (0, 0, 255), -1)
    cv2.putText(vis, "REC", (40, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 0, 255), 2)
    return vis


def resolve_output_path() -> Path:
    out_dir = Path(OUTPUT_DIR)
    if not out_dir.is_absolute():
        out_dir = SCRIPT_DIR / out_dir
    out_dir.mkdir(parents=True, exist_ok=True)
    if OUTPUT_NAME:
        return out_dir / OUTPUT_NAME
    stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    return out_dir / f"kinect_{stamp}.mp4"


def main() -> int:
    output_path = resolve_output_path()
    preview_path = output_path.with_suffix(".jpg")

    use_preview = SHOW_PREVIEW and tkinter_available()
    if SHOW_PREVIEW and not use_preview:
        print("Warning: no DISPLAY, preview disabled.", file=sys.stderr)

    serial = None if DEVICE_ID >= 0 else KINECT_SERIAL
    print(f"Opening Kinect serial={KINECT_SERIAL}, fps={CAMERA_FPS} ...")
    k4a = open_kinect(serial=serial, device_id=DEVICE_ID, fps=CAMERA_FPS)
    print(f"Opened: serial={k4a.serial}, output={output_path}")

    for _ in range(5):
        k4a.get_capture(timeout=1000)

    viewer = PreviewWindow("Kinect Recorder", DISPLAY_WIDTH) if use_preview else None
    writer = None
    frame_count = 0
    t_start = time.time()
    t_fps = time.time()
    fps_count = 0
    actual_fps = 0.0
    frame_interval = 1.0 / max(1, CAMERA_FPS)

    try:
        while True:
            elapsed = time.time() - t_start
            if RECORD_SECONDS > 0 and elapsed >= RECORD_SECONDS:
                break
            if viewer is not None and viewer.should_quit():
                break

            t_frame = time.time()
            capture = k4a.get_capture(timeout=1000)
            if capture is None or capture.color is None:
                if viewer is not None:
                    viewer.show(
                        np.zeros((720, 1280, 3), dtype=np.uint8),
                        elapsed,
                        frame_count,
                        actual_fps,
                    )
                continue

            frame_bgr = cv2.cvtColor(capture.color, cv2.COLOR_BGRA2BGR)
            frame_out = draw_rec_badge(frame_bgr)

            if writer is None:
                h, w = frame_out.shape[:2]
                writer = open_video_writer(output_path, w, h, float(CAMERA_FPS))
                print(f"Recording {w}x{h} @ {CAMERA_FPS} fps -> {output_path}")

            writer.write(frame_out)
            frame_count += 1
            fps_count += 1

            if SAVE_PREVIEW_JPG and frame_count == 1:
                cv2.imwrite(str(preview_path), frame_bgr)
                print(f"Preview saved: {preview_path}")

            dt = time.time() - t_fps
            if dt >= 1.0:
                actual_fps = fps_count / dt
                fps_count = 0
                t_fps = time.time()

            if viewer is not None:
                viewer.show(frame_out, elapsed, frame_count, actual_fps)

            sleep_s = frame_interval - (time.time() - t_frame)
            if sleep_s > 0:
                time.sleep(sleep_s)

    finally:
        k4a.stop()
        if writer is not None:
            writer.release()
        if viewer is not None:
            viewer.close()

    elapsed = time.time() - t_start
    if frame_count == 0:
        print("ERROR: no frames captured", file=sys.stderr)
        output_path.unlink(missing_ok=True)
        return 1

    print(f"Done: {frame_count} frames, {elapsed:.1f}s, avg {frame_count / elapsed:.1f} fps")
    print(f"Saved: {output_path}")
    print(f"Detect: python tool/detect_video.py --video {output_path} --text 鼠标 --infer-every 3")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
