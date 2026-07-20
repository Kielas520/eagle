"""抓取视觉 ROI：像素矩形，框中心落在 ROI 外则丢弃目标。"""

from __future__ import annotations

import json
from pathlib import Path
from typing import Any


def normalize_roi(roi: dict | None) -> dict | None:
    """返回规范化 ROI；未启用或无效则 None。"""
    if not roi or not isinstance(roi, dict):
        return None
    if not bool(roi.get("enabled", False)):
        return None
    try:
        x1, y1 = float(roi["x1"]), float(roi["y1"])
        x2, y2 = float(roi["x2"]), float(roi["y2"])
    except (KeyError, TypeError, ValueError):
        return None
    xa, xb = sorted((x1, x2))
    ya, yb = sorted((y1, y2))
    if xb - xa < 4 or yb - ya < 4:
        return None
    out = {
        "enabled": True,
        "x1": xa,
        "y1": ya,
        "x2": xb,
        "y2": yb,
        "image_width": int(roi.get("image_width") or 0),
        "image_height": int(roi.get("image_height") or 0),
        "require_center_inside": bool(roi.get("require_center_inside", True)),
    }
    return out


def scale_roi_to_frame(roi: dict, frame_w: int, frame_h: int) -> dict:
    """按标定分辨率缩放到当前帧尺寸。"""
    rw = int(roi.get("image_width") or 0)
    rh = int(roi.get("image_height") or 0)
    if rw <= 0 or rh <= 0 or (rw == frame_w and rh == frame_h):
        return {
            **roi,
            "x1": float(roi["x1"]),
            "y1": float(roi["y1"]),
            "x2": float(roi["x2"]),
            "y2": float(roi["y2"]),
        }
    sx = float(frame_w) / float(rw)
    sy = float(frame_h) / float(rh)
    return {
        **roi,
        "x1": float(roi["x1"]) * sx,
        "y1": float(roi["y1"]) * sy,
        "x2": float(roi["x2"]) * sx,
        "y2": float(roi["y2"]) * sy,
        "image_width": frame_w,
        "image_height": frame_h,
    }


def box_center_xy(box: dict) -> tuple[float, float]:
    return (
        0.5 * (float(box["x1"]) + float(box["x2"])),
        0.5 * (float(box["y1"]) + float(box["y2"])),
    )


def point_in_roi(u: float, v: float, roi: dict) -> bool:
    return (
        float(roi["x1"]) <= u <= float(roi["x2"])
        and float(roi["y1"]) <= v <= float(roi["y2"])
    )


def filter_items_by_roi(
    items: list[dict],
    roi: dict | None,
    *,
    frame_w: int | None = None,
    frame_h: int | None = None,
) -> tuple[list[dict], list[dict]]:
    """按框中心过滤；返回 (保留, 丢弃[带 skip_reason])。roi 未启用则原样返回。"""
    nroi = normalize_roi(roi)
    if nroi is None:
        return list(items), []
    if frame_w and frame_h:
        nroi = scale_roi_to_frame(nroi, int(frame_w), int(frame_h))
    kept: list[dict] = []
    dropped: list[dict] = []
    for it in items:
        box = it.get("box")
        if not box:
            d = dict(it)
            d["skip_reason"] = "无检测框"
            dropped.append(d)
            continue
        cu, cv = box_center_xy(box)
        if point_in_roi(cu, cv, nroi):
            kept.append(it)
        else:
            d = dict(it)
            d["skip_reason"] = "ROI外(框中心不在橙框内)"
            dropped.append(d)
    return kept, dropped


def draw_roi_overlay(draw, roi: dict | None, *, font=None, frame_size: tuple[int, int] | None = None) -> None:
    """在 PIL ImageDraw 上画橙色 ROI 框。"""
    nroi = normalize_roi(roi)
    if nroi is None:
        return
    if frame_size is not None:
        nroi = scale_roi_to_frame(nroi, int(frame_size[0]), int(frame_size[1]))
    x1, y1, x2, y2 = (
        float(nroi["x1"]),
        float(nroi["y1"]),
        float(nroi["x2"]),
        float(nroi["y2"]),
    )
    # 外框
    draw.rectangle((x1, y1, x2, y2), outline=(255, 140, 0), width=3)
    # 角标
    for ax, ay in ((x1, y1), (x2, y1), (x1, y2), (x2, y2)):
        draw.ellipse((ax - 4, ay - 4, ax + 4, ay + 4), fill=(255, 140, 0))
    draw.text(
        (x1 + 4, max(4, y1 - 18)),
        "ROI (only inside)",
        fill=(255, 140, 0),
        font=font,
    )


def roi_dict_for_params(
    x1: float,
    y1: float,
    x2: float,
    y2: float,
    *,
    image_width: int,
    image_height: int,
    enabled: bool = True,
) -> dict[str, Any]:
    xa, xb = sorted((float(x1), float(x2)))
    ya, yb = sorted((float(y1), float(y2)))
    return {
        "enabled": bool(enabled),
        "x1": round(xa, 1),
        "y1": round(ya, 1),
        "x2": round(xb, 1),
        "y2": round(yb, 1),
        "image_width": int(image_width),
        "image_height": int(image_height),
        "require_center_inside": True,
        "_comment": "像素坐标(彩色图)。框中心在 ROI 外的目标不抓。用 bash tool/draw_grasp_roi.sh 鼠标划定",
    }


def save_roi_to_grasp_params(
    roi: dict,
    params_path: Path,
) -> None:
    """写入 grasp_params.json 的 vision.roi，保留其它字段与注释键。"""
    path = Path(params_path).expanduser()
    data = json.loads(path.read_text(encoding="utf-8"))
    if not isinstance(data, dict):
        raise ValueError("grasp_params 须为 JSON object")
    vision = data.get("vision")
    if not isinstance(vision, dict):
        vision = {}
        data["vision"] = vision
    # 去掉旧注释键后写入完整 roi
    vision["roi"] = {
        k: v
        for k, v in roi.items()
        if not str(k).startswith("_comment")
    }
    vision["roi"]["_comment"] = (
        "像素 ROI；enabled=true 时只抓框中心落在矩形内的目标。"
        "用 bash tool/draw_grasp_roi.sh 划定并保存"
    )
    path.write_text(
        json.dumps(data, ensure_ascii=False, indent=2) + "\n",
        encoding="utf-8",
    )
