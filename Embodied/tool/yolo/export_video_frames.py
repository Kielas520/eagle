#!/usr/bin/env python3
"""从 MP4 抽帧，供 YOLO 标注使用。

示例：
    conda activate locateanything
    cd ~/eagle/Embodied
    python tool/export_video_frames.py --video examples/kinect_20250707_120000.mp4
    python tool/export_video_frames.py --video examples/*.mp4 --every 5 --out datasets/mouse/raw_images
"""

import argparse
import sys
from pathlib import Path

_ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(_ROOT / "lib"))
import lib.emb_path  # noqa: F401
from lib.emb_path import ROOT

import cv2


def export_video(
    video_path: Path,
    out_dir: Path,
    every: int,
    max_frames: int,
    prefix: str,
) -> int:
    cap = cv2.VideoCapture(str(video_path))
    if not cap.isOpened():
        print(f"[skip] cannot open {video_path}", file=sys.stderr)
        return 0

    stem = prefix or video_path.stem
    out_dir.mkdir(parents=True, exist_ok=True)
    saved = 0
    idx = 0

    while True:
        ok, frame = cap.read()
        if not ok:
            break
        if idx % every == 0:
            name = f"{stem}_{idx:06d}.jpg"
            cv2.imwrite(str(out_dir / name), frame)
            saved += 1
            if max_frames and saved >= max_frames:
                break
        idx += 1

    cap.release()
    print(f"[ok] {video_path.name}: {saved} frames -> {out_dir}")
    return saved


def main() -> int:
    parser = argparse.ArgumentParser(description="MP4 抽帧用于 YOLO 数据集")
    parser.add_argument("--video", nargs="+", required=True, help="MP4 路径，支持多个")
    parser.add_argument("--out", default="datasets/mouse/raw_images", help="输出目录")
    parser.add_argument("--every", type=int, default=3, help="每隔 N 帧保存 1 张")
    parser.add_argument("--max-frames", type=int, default=0, help="每个视频最多保存张数，0=不限")
    parser.add_argument("--prefix", default="", help="文件名前缀，默认用视频名")
    args = parser.parse_args()

    if args.every < 1:
        print("--every 必须 >= 1", file=sys.stderr)
        return 1

    out_dir = Path(args.out)
    if not out_dir.is_absolute():
        out_dir = ROOT / out_dir
    total = 0
    for item in args.video:
        path = Path(item)
        if not path.is_absolute():
            path = ROOT / path
        if not path.is_file():
            print(f"[skip] not found: {path}", file=sys.stderr)
            continue
        total += export_video(path, out_dir, args.every, args.max_frames, args.prefix)

    print(f"Done. total frames: {total}")
    return 0 if total else 1


if __name__ == "__main__":
    raise SystemExit(main())
