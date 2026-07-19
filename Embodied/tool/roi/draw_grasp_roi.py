#!/usr/bin/env python3
"""鼠标在 Kinect 画面上划定抓取 ROI，退出时写入 grasp_params.json。

用法（Embodied/）：
  bash tool/roi/draw_grasp_roi.sh
  python tool/roi/draw_grasp_roi.py --params config/grasp_params.json

操作：
  左键拖拽画矩形；r 清空；s / Enter 保存并退出；q / Esc 不保存退出。
"""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

import cv2
import numpy as np

_ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(_ROOT))
import lib.emb_path  # noqa: F401

from lib.grasp.params import DEFAULT_PARAMS, load_grasp_params
from lib.camera.kinect import open_kinect
from lib.vision_roi import (
    normalize_roi,
    roi_dict_for_params,
    save_roi_to_grasp_params,
    scale_roi_to_frame,
)


class RoiDrawer:
    def __init__(self, frame_shape: tuple[int, int], initial: dict | None = None):
        self.h, self.w = frame_shape
        self.drawing = False
        self.x0 = self.y0 = 0
        self.x1 = self.y1 = 0
        self.has_box = False
        if initial:
            r = scale_roi_to_frame(initial, self.w, self.h)
            self.x0, self.y0 = int(r["x1"]), int(r["y1"])
            self.x1, self.y1 = int(r["x2"]), int(r["y2"])
            self.has_box = True

    def on_mouse(self, event, x, y, _flags, _param) -> None:
        if event == cv2.EVENT_LBUTTONDOWN:
            self.drawing = True
            self.x0, self.y0 = x, y
            self.x1, self.y1 = x, y
            self.has_box = True
        elif event == cv2.EVENT_MOUSEMOVE and self.drawing:
            self.x1, self.y1 = x, y
        elif event == cv2.EVENT_LBUTTONUP:
            self.drawing = False
            self.x1, self.y1 = x, y
            self.has_box = abs(self.x1 - self.x0) > 4 and abs(self.y1 - self.y0) > 4

    def current_xyxy(self) -> tuple[int, int, int, int] | None:
        if not self.has_box:
            return None
        x1, x2 = sorted((self.x0, self.x1))
        y1, y2 = sorted((self.y0, self.y1))
        x1 = max(0, min(self.w - 1, x1))
        x2 = max(0, min(self.w - 1, x2))
        y1 = max(0, min(self.h - 1, y1))
        y2 = max(0, min(self.h - 1, y2))
        if x2 - x1 < 4 or y2 - y1 < 4:
            return None
        return x1, y1, x2, y2


def main() -> int:
    p = argparse.ArgumentParser(description="鼠标划定抓取 ROI → grasp_params.json")
    p.add_argument("--params", type=Path, default=DEFAULT_PARAMS)
    p.add_argument("--kinect-serial", default=None)
    p.add_argument("--disable", action="store_true", help="保存 enabled=false（清空选用）")
    args = p.parse_args()

    cfg = load_grasp_params(args.params)
    vision = cfg.get("vision") or {}
    serial = args.kinect_serial or str(vision.get("kinect_serial", "000030413612"))
    existing = normalize_roi(vision.get("roi"))

    print(f"[roi] params={args.params.resolve()}")
    print(f"[roi] Opening Kinect serial={serial} ...")
    k4a = open_kinect(serial=serial, device_id=-1, fps=15, depth=False)
    win = "Draw grasp ROI (drag | r=reset | s/Enter=save | q=quit)"
    cv2.namedWindow(win, cv2.WINDOW_NORMAL)

    drawer: RoiDrawer | None = None
    try:
        while True:
            cap = k4a.get_capture(timeout=2000)
            if cap is None or cap.color is None:
                continue
            frame = cv2.cvtColor(cap.color, cv2.COLOR_BGRA2BGR)
            h, w = frame.shape[:2]
            if drawer is None:
                drawer = RoiDrawer((h, w), existing)
                cv2.setMouseCallback(win, drawer.on_mouse)

            vis = frame.copy()
            # 半透明遮罩 ROI 外变暗
            xyxy = drawer.current_xyxy()
            if xyxy is not None:
                x1, y1, x2, y2 = xyxy
                mask = np.zeros(vis.shape[:2], dtype=np.uint8)
                mask[y1 : y2 + 1, x1 : x2 + 1] = 255
                darkened = (vis.astype(np.float32) * 0.45).astype(np.uint8)
                vis = np.where(mask[:, :, None] == 255, vis, darkened)
                cv2.rectangle(vis, (x1, y1), (x2, y2), (0, 140, 255), 2)
                cv2.putText(
                    vis,
                    f"ROI {x2-x1}x{y2-y1}px",
                    (x1 + 6, max(24, y1 - 8)),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.7,
                    (0, 140, 255),
                    2,
                    cv2.LINE_AA,
                )
            else:
                cv2.putText(
                    vis,
                    "Drag LMB to draw ROI",
                    (20, 40),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.8,
                    (0, 200, 255),
                    2,
                    cv2.LINE_AA,
                )
            cv2.putText(
                vis,
                "r=reset  s/Enter=save  q=quit without save",
                (20, h - 20),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.55,
                (220, 220, 220),
                1,
                cv2.LINE_AA,
            )
            cv2.imshow(win, vis)
            key = cv2.waitKey(1) & 0xFF
            if key in (ord("q"), 27):
                print("[roi] 未保存，退出")
                return 0
            if key == ord("r"):
                drawer.has_box = False
                drawer.x0 = drawer.y0 = drawer.x1 = drawer.y1 = 0
                print("[roi] 已清空")
            if key in (ord("s"), 13):
                if args.disable:
                    roi = roi_dict_for_params(
                        0, 0, 1, 1, image_width=w, image_height=h, enabled=False
                    )
                    # 保留已有框但禁用
                    if xyxy is not None:
                        roi = roi_dict_for_params(
                            *xyxy, image_width=w, image_height=h, enabled=False
                        )
                    elif existing:
                        roi = {
                            **existing,
                            "enabled": False,
                            "image_width": w,
                            "image_height": h,
                        }
                else:
                    if xyxy is None:
                        print("[roi] 请先拖出矩形再保存")
                        continue
                    roi = roi_dict_for_params(
                        *xyxy, image_width=w, image_height=h, enabled=True
                    )
                save_roi_to_grasp_params(roi, args.params)
                print(f"[roi] 已写入 {args.params.resolve()}")
                print(json.dumps(roi, ensure_ascii=False, indent=2))
                return 0
    finally:
        k4a.stop()
        cv2.destroyAllWindows()


if __name__ == "__main__":
    raise SystemExit(main())
