#!/usr/bin/env python3
"""单图 + 文字 → LocateAnything 检测框（无需相机）。

直接运行（无需命令行参数）：
    conda activate locateanything
    cd /home/qingyan/eagle/Embodied
    python tool/detect_by_text.py

修改下方 ===== 用户配置 ===== 区域的参数即可。
"""

import os
from pathlib import Path

# =============================================================================
# 用户配置 — 修改这里的参数，保存后直接 python tool/detect_by_text.py 启动
# =============================================================================

# 检测目标文字（自然语言描述，支持中文，如 "快递盒"）
TEXT = "person"

# 检测模式：
#   "phrase"   — 多目标，Locate all instances（与 detect_video.py 一致，推荐）
#   "category" — 类别名列表，TEXT 用逗号分隔，如 "cup,bottle"
MODE = "phrase"

# LocateAnything 模型目录
MODEL_PATH = os.environ.get("LA_MODEL_PATH", str(Path.home() / "eagle" / "eagle_models" / "LocateAnything-3B"))

# 输入图片路径
IMAGE = os.environ.get("LA_MODEL_PATH", str(Path.home() / "eagle" / "eagle_models" / "LocateAnything-3B")) + "/assets/dense_object_detection.png"

# 可视化结果保存路径；None 表示自动命名为 <原文件名>_detected.<后缀>
OUTPUT = None  # 例: "examples/my_image_detected.jpg"

# 检测结果 JSON 保存路径；None 表示不保存
JSON_PATH = None  # 例: "examples/my_image_detected.json"

# True = 打印模型内部耗时统计
VERBOSE_MODEL = False

# =============================================================================
# 程序实现（一般无需修改）
# =============================================================================

import json
import sys
import os
from pathlib import Path

_ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(_ROOT / "lib"))
import lib.emb_path  # noqa: F401
from lib.emb_path import ROOT

from PIL import Image, ImageDraw

from lib.vision.vlm import LocateAnythingWorker


def sanitize_box(box: dict, img_w: int, img_h: int, min_size: int = 4) -> dict | None:
    """Normalize/clamp box coords; return None if invalid (avoids PIL draw crash)."""
    x1 = min(float(box["x1"]), float(box["x2"]))
    y1 = min(float(box["y1"]), float(box["y2"]))
    x2 = max(float(box["x1"]), float(box["x2"]))
    y2 = max(float(box["y1"]), float(box["y2"]))
    x1 = max(0, min(img_w - 1, x1))
    y1 = max(0, min(img_h - 1, y1))
    x2 = max(0, min(img_w, x2))
    y2 = max(0, min(img_h, y2))
    if x2 - x1 < min_size or y2 - y1 < min_size:
        return None
    out = {"x1": x1, "y1": y1, "x2": x2, "y2": y2}
    for key in ("track_id", "class_name", "class_id", "confidence", "business_id"):
        if key in box:
            out[key] = box[key]
    return out


def sanitize_boxes(boxes: list[dict], img_w: int, img_h: int) -> list[dict]:
    out: list[dict] = []
    for box in boxes:
        clean = sanitize_box(box, img_w, img_h)
        if clean is not None:
            out.append(clean)
    return out


def draw_boxes(image: Image.Image, boxes: list[dict], labels: list[str] | None = None) -> Image.Image:
    out = image.copy()
    draw = ImageDraw.Draw(out)
    img_w, img_h = image.size
    clean_boxes = sanitize_boxes(boxes, img_w, img_h)
    for i, box in enumerate(clean_boxes):
        xy = (box["x1"], box["y1"], box["x2"], box["y2"])
        draw.rectangle(xy, outline="lime", width=3)
        label = labels[i] if labels and i < len(labels) else f"#{i + 1}"
        draw.text((box["x1"], max(0, box["y1"] - 14)), label, fill="lime")
    return out


def main() -> int:
    image_path = Path(IMAGE)
    model_path = Path(MODEL_PATH)

    if not image_path.exists():
        print(f"Image not found: {image_path}", file=sys.stderr)
        return 1
    if not model_path.exists() and "/" not in str(model_path):
        print(f"Model not found: {model_path}", file=sys.stderr)
        return 1

    print(f"Loading model from {model_path} ...")
    worker = LocateAnythingWorker(str(model_path))
    img = Image.open(image_path).convert("RGB")
    print(f"Image: {image_path} ({img.width}x{img.height})")
    print(f"Query ({MODE}): {TEXT}")

    if MODE == "category":
        categories = [c.strip() for c in TEXT.split(",") if c.strip()]
        result = worker.detect(img, categories, verbose=VERBOSE_MODEL)
    else:
        result = worker.ground_multi(img, TEXT, verbose=VERBOSE_MODEL)

    answer = result.get("answer", "")
    boxes = worker.parse_boxes(answer, img.width, img.height)
    points = worker.parse_points(answer, img.width, img.height)

    payload = {
        "image": str(image_path),
        "query": TEXT,
        "mode": MODE,
        "raw_answer": answer,
        "boxes": boxes,
        "points": points,
    }
    print(json.dumps(payload, ensure_ascii=False, indent=2))

    if boxes or points:
        vis = draw_boxes(img, boxes, labels=[TEXT] * len(boxes)) if boxes else img.copy()
        if points:
            draw = ImageDraw.Draw(vis)
            for pt in points:
                r = 6
                draw.ellipse((pt["x"] - r, pt["y"] - r, pt["x"] + r, pt["y"] + r), fill="red", outline="white")
        out_path = Path(OUTPUT) if OUTPUT else image_path.with_name(image_path.stem + "_detected" + image_path.suffix)
        vis.save(out_path)
        print(f"Saved visualization: {out_path}")

    if JSON_PATH:
        json_path = Path(JSON_PATH)
        json_path.write_text(json.dumps(payload, ensure_ascii=False, indent=2), encoding="utf-8")
        print(f"Saved JSON: {json_path}")

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
