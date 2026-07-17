#!/usr/bin/env python3
"""下载 Ultralytics YOLO 官方 COCO 预训练权重到 eagle_models/yolo/"""

from __future__ import annotations

import shutil
import sys
from pathlib import Path

_DEFAULT = Path(__file__).resolve().parents[3] / "eagle_models" / "yolo"
DEST_DIR = _DEFAULT
DEFAULT_MODELS = ["yolov8n.pt", "yolov8s.pt"]


def download_one(name: str, dest_dir: Path) -> Path:
    dest = dest_dir / name
    if dest.is_file() and dest.stat().st_size > 1_000_000:
        print(f"[skip] {dest} ({dest.stat().st_size // 1024} KB)")
        return dest

    from ultralytics import YOLO
    from ultralytics.utils import SETTINGS

    print(f"[download] {name} ...")
    model = YOLO(name)
    src = Path(getattr(model, "ckpt_path", None) or name)
    if not src.is_file():
        src = Path(SETTINGS["weights_dir"]) / name
    if not src.is_file() and src.name != name:
        src = Path(name)

    if not src.is_file():
        raise FileNotFoundError(f"Cannot locate downloaded weight for {name}")

    dest_dir.mkdir(parents=True, exist_ok=True)
    if src.resolve() != dest.resolve():
        shutil.copy2(src, dest)
    print(f"[ok] {dest} ({dest.stat().st_size // 1024} KB)")
    return dest


def main(argv: list[str]) -> int:
    names = argv or DEFAULT_MODELS
    print(f"Target directory: {DEST_DIR}")
    for name in names:
        download_one(name, DEST_DIR)
    print("Done.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main(sys.argv[1:]))
