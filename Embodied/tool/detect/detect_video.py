#!/usr/bin/env python3
"""MP4 离线检测：LocateAnything 逐帧推理，导出带框视频。

与 detect_kinect_live.py 不同：离线无墙钟压力，默认每帧都跑 VLM（INFER_EVERY=1），
追求成片精度而非实时帧率。

直接运行（无需命令行参数）：
    conda activate locateanything
    cd /home/qingyan/eagle/Embodied
    python tool/detect_video.py

修改下方 ===== 用户配置 ===== 区域的参数即可。
"""

import os
from pathlib import Path

# =============================================================================
# 用户配置 — 修改这里的参数，保存后直接 python tool/detect_video.py 启动
# =============================================================================

# 检测目标文字（自然语言描述，支持中文，如 "快递盒"）
TEXT = "package"

# 检测模式：
#   "phrase"   — 多目标，Locate all instances（推荐）
#   "single"   — 单目标，Locate a single instance
#   "category" — 类别名列表，TEXT 用逗号分隔，如 "cup,bottle"
MODE = "phrase"

# LocateAnything 模型目录
MODEL_PATH = os.environ.get("LA_MODEL_PATH", str(Path.home() / "eagle" / "eagle_models" / "LocateAnything-3B"))

# 输入 MP4 路径（相对路径基于 Embodied/ 根目录）
VIDEO = "examples/package.mp4"

# 输出 MP4 路径；None 表示自动命名为 <原文件名>_detected.mp4
OUTPUT = None  # 例: "examples/shubiao_detected.mp4"

# 每帧推理结果 JSONL 保存路径；None 表示不保存
JSON_PATH = None  # 例: "examples/shubiao_detected.jsonl"

# 每 N 帧跑一次 VLM（离线默认 1 = 每帧推理，成片框最准）
# 设为 2/3/… 可缩短总耗时，但中间帧直接复用上一帧框（无追踪），运动目标会显「跳框」
# 仅建议在物体基本静止、快速试跑时使用；实时预览请改 detect_kinect_live.py
INFER_EVERY = 1

# VLM 推理前缩放比例（离线默认 1.0 = 全分辨率，精度优先）
# 0.75 / 0.6 可加速，适合长视频试跑或显存紧张时
INFER_SCALE = 1.0

# 最多处理帧数；0 表示处理全部（调试时可设小值，如 30）
MAX_FRAMES = 0

# 从第几帧开始处理（跳过此前帧，用于续跑或截取片段）
START_FRAME = 0

# True = 打印模型内部耗时统计
VERBOSE_MODEL = False

# =============================================================================
# 程序实现（一般无需修改）
# =============================================================================

import json
import shutil
import subprocess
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
from PIL import Image, ImageDraw

from tool.detect.detect_by_text import draw_boxes, sanitize_boxes
from lib.vision.vlm import LocateAnythingWorker


def infer_boxes(
    worker,
    frame_rgb: Image.Image,
    text: str,
    mode: str,
    verbose: bool,
    infer_scale: float = 1.0,
):
    from lib.vision.vlm_client import LocateAnythingRemoteClient

    if isinstance(worker, LocateAnythingRemoteClient):
        answer, boxes, points, gpu_ms = worker.detect_remote(
            frame_rgb, text, mode, infer_scale=infer_scale, verbose=verbose
        )
        return answer, boxes, points, gpu_ms

    w, h = frame_rgb.size
    if infer_scale < 1.0:
        nw, nh = max(1, int(w * infer_scale)), max(1, int(h * infer_scale))
        infer_rgb = frame_rgb.resize((nw, nh), Image.BILINEAR)
    else:
        infer_rgb = frame_rgb

    result, gpu_ms = worker.run_mode(infer_rgb, text, mode, verbose=verbose)

    answer = result.get("answer", "")
    boxes = worker.parse_boxes(answer, infer_rgb.width, infer_rgb.height)
    points = worker.parse_points(answer, infer_rgb.width, infer_rgb.height)
    boxes = sanitize_boxes(boxes, infer_rgb.width, infer_rgb.height)

    if infer_scale < 1.0:
        sx, sy = w / infer_rgb.width, h / infer_rgb.height
        for box in boxes:
            box["x1"] *= sx
            box["y1"] *= sy
            box["x2"] *= sx
            box["y2"] *= sy
        for pt in points:
            pt["x"] *= sx
            pt["y"] *= sy

    return answer, boxes, points, gpu_ms


def open_video_writer(path: Path, width: int, height: int, fps: float):
    """Prefer ffmpeg H.264 for broad player compatibility."""
    ffmpeg = shutil.which("ffmpeg")
    if ffmpeg:
        proc = subprocess.Popen(
            [
                ffmpeg,
                "-y",
                "-f",
                "rawvideo",
                "-vcodec",
                "rawvideo",
                "-pix_fmt",
                "bgr24",
                "-s",
                f"{width}x{height}",
                "-r",
                f"{fps:.6f}",
                "-i",
                "-",
                "-an",
                "-c:v",
                "libx264",
                "-pix_fmt",
                "yuv420p",
                "-movflags",
                "+faststart",
                str(path),
            ],
            stdin=subprocess.PIPE,
            stderr=subprocess.DEVNULL,
        )
        return _FfmpegWriter(proc)

    for codec in ("avc1", "mp4v", "XVID"):
        writer = cv2.VideoWriter(str(path), cv2.VideoWriter_fourcc(*codec), fps, (width, height))
        if writer.isOpened():
            print(f"Warning: ffmpeg not found, using OpenCV codec {codec!r} (may not play everywhere)")
            return _Cv2Writer(writer)
        writer.release()
    raise RuntimeError(f"Failed to open video writer: {path}")


class _FfmpegWriter:
    def __init__(self, proc: subprocess.Popen):
        self.proc = proc

    def write(self, frame_bgr: np.ndarray) -> None:
        self.proc.stdin.write(frame_bgr.tobytes())

    def release(self) -> None:
        if self.proc.stdin:
            self.proc.stdin.close()
        ret = self.proc.wait()
        if ret != 0:
            raise RuntimeError("ffmpeg failed while writing output video")


class _Cv2Writer:
    def __init__(self, writer: cv2.VideoWriter):
        self.writer = writer

    def write(self, frame_bgr: np.ndarray) -> None:
        self.writer.write(frame_bgr)

    def release(self) -> None:
        self.writer.release()


def pil_to_bgr(image: Image.Image) -> np.ndarray:
    return cv2.cvtColor(np.array(image), cv2.COLOR_RGB2BGR)


def main() -> int:
    video_path = Path(VIDEO)
    model_path = Path(MODEL_PATH)

    if INFER_EVERY < 1:
        print("INFER_EVERY must be >= 1", file=sys.stderr)
        return 1
    if not video_path.is_absolute():
        video_path = ROOT / video_path
    if not video_path.exists():
        print(f"Video not found: {video_path}", file=sys.stderr)
        return 1

    output_path = Path(OUTPUT) if OUTPUT else video_path.with_name(video_path.stem + "_detected.mp4")
    json_path = Path(JSON_PATH) if JSON_PATH else None

    cap = cv2.VideoCapture(str(video_path))
    if not cap.isOpened():
        print(f"Failed to open video: {video_path}", file=sys.stderr)
        return 1

    src_fps = cap.get(cv2.CAP_PROP_FPS) or 30.0
    width = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH))
    height = int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
    total_frames = int(cap.get(cv2.CAP_PROP_FRAME_COUNT))
    print(f"Video: {video_path} ({width}x{height}, {src_fps:.2f} fps, ~{total_frames} frames)")
    print(f"Query ({MODE}): {TEXT}")
    if INFER_EVERY > 1:
        print(
            f"Infer every {INFER_EVERY} frame(s) (intermediate frames reuse boxes), "
            f"scale {INFER_SCALE}, output: {output_path}"
        )
    else:
        print(f"Infer every frame, scale {INFER_SCALE}, output: {output_path}")

    print(f"Loading model from {model_path} ...")
    t0 = time.time()
    worker = LocateAnythingWorker(str(model_path))
    print(f"Model loaded in {time.time() - t0:.1f}s")

    writer = open_video_writer(output_path, width, height, src_fps)
    json_file = open(json_path, "w", encoding="utf-8") if json_path else None

    last_boxes: list[dict] = []
    last_points: list[dict] = []
    frame_idx = 0
    written = 0
    infer_count = 0
    t_start = time.time()

    try:
        while True:
            ok, frame_bgr = cap.read()
            if not ok:
                break
            if frame_idx < START_FRAME:
                frame_idx += 1
                continue
            if MAX_FRAMES and written >= MAX_FRAMES:
                break

            frame_rgb = Image.fromarray(cv2.cvtColor(frame_bgr, cv2.COLOR_BGR2RGB))
            run_infer = (frame_idx - START_FRAME) % INFER_EVERY == 0

            if run_infer:
                infer_count += 1
                t_inf = time.time()
                answer, boxes, points, gpu_ms = infer_boxes(
                    worker,
                    frame_rgb,
                    TEXT,
                    MODE,
                    verbose=VERBOSE_MODEL,
                    infer_scale=INFER_SCALE,
                )
                infer_ms = (time.time() - t_inf) * 1000
                last_boxes, last_points = boxes, points
                msg = (
                    f"[infer {infer_count}] frame {frame_idx}: "
                    f"{len(boxes)} box(es), {len(points)} point(s), {infer_ms:.0f} ms"
                )
                if gpu_ms is not None:
                    msg += f", gpu {gpu_ms:.0f} ms"
                print(msg)
                if json_file:
                    json_file.write(
                        json.dumps(
                            {
                                "frame_idx": frame_idx,
                                "query": TEXT,
                                "raw_answer": answer,
                                "boxes": boxes,
                                "points": points,
                            },
                            ensure_ascii=False,
                        )
                        + "\n"
                    )
                    json_file.flush()

            vis = draw_boxes(frame_rgb, last_boxes, labels=[TEXT] * len(last_boxes))
            if last_points:
                draw = ImageDraw.Draw(vis)
                for pt in last_points:
                    r = 6
                    draw.ellipse((pt["x"] - r, pt["y"] - r, pt["x"] + r, pt["y"] + r), fill="red", outline="white")

            writer.write(pil_to_bgr(vis))
            written += 1
            frame_idx += 1
    finally:
        cap.release()
        writer.release()
        if json_file:
            json_file.close()

    elapsed = time.time() - t_start
    print(
        f"Done: wrote {written} frame(s), {infer_count} inference(s), "
        f"{elapsed:.1f}s total -> {output_path}"
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
