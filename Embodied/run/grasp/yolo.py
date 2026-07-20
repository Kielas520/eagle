#!/usr/bin/env python3
"""YOLO 3D 抓取（once / 连续 loop）。

流程（每抓一次）：
  1) MoveJ → home（仅首轮可动双臂；左手此后锁定）
  2) 开爪 → 视觉 → MoveP（Y 再 X）→ 闭爪
  3) via → drop 开爪 → via → home（仅右臂）

--loop：持续识别；多目标按 base 平面距离近→远抓；继承 Z 限位等保护。

⚠️  默认 dry-run。真机须你本人加 --yes。

示例：
  bash tool/yolo_grasp.sh --preview
  bash tool/yolo_grasp.sh --loop --mock-xyz-base '0.50,-0.30,-0.35;0.60,-0.25,-0.35'
  bash tool/yolo_grasp.sh --loop --yes   # 仅你自己手动加
"""
from __future__ import annotations

import argparse
import json
import sys
import time
import uuid
import os
from pathlib import Path

import numpy as np

_EMB = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(_EMB / "lib"))
import lib.emb_path  # noqa: F401

try:
    import websocket
except ImportError:
    print("pip install websocket-client", file=sys.stderr)
    raise

# ── 默认配置（可用 CLI 覆盖）──────────────────────────────────────────────
DEFAULT_HOME_JSON = _EMB / "config" / "home.json"
DEFAULT_YOLO = os.environ.get("YOLO_MODEL", str(Path.home() / "eagle" / "eagle_models" / "yolo" / "yolov8s.pt"))
DEFAULT_HANDEYE_GLOB = str(_EMB / "calib_data" / "handeye" / "**" / "*_calibration.json")

WS_RIGHT = ((0.250, 0.732), (-0.900, 0.213), (-0.673, 0.5))
WS_LEFT = ((0.250, 0.732), (-0.213, 0.900), (-0.673, 0.5))

TITLE_MOVEJ = "request_movej"
TITLE_MOVEJ_RESP = "response_movej"
TITLE_MOVEP = "request_movep"
TITLE_MOVEP_RESP = "response_movep"
TITLE_GET_POSE = "request_get_move_pose"
TITLE_GET_POSE_RESP = "response_get_move_pose"
TITLE_CLAW_SET = "request_set_limx_2fclaw_cmd"
TITLE_CLAW_SET_RESP = "response_set_limx_2fclaw_cmd"


def _msg(accid: str, title: str, data: dict | None = None) -> dict:
    return {
        "accid": accid,
        "title": title,
        "timestamp": int(time.time() * 1000),
        "guid": uuid.uuid4().hex,
        "data": data or {},
    }


def _recv_until(ws, expect: str, guid: str | None, timeout: float) -> dict | None:
    deadline = time.time() + timeout
    while time.time() < deadline:
        raw = json.loads(ws.recv())
        if raw.get("title") == "notify_robot_info":
            st = (raw.get("data") or {}).get("status")
            print(f"[notify] status={st}")
            continue
        if raw.get("title") != expect:
            continue
        if guid is not None and raw.get("guid") != guid:
            continue
        return raw
    return None


def _norm_quat_wxyz(q: list[float]) -> list[float]:
    n = sum(x * x for x in q) ** 0.5
    if n < 1e-9:
        raise ValueError("四元数范数过小")
    return [x / n for x in q]


def _latest_handeye(pattern: str) -> Path:
    import glob

    files = sorted(glob.glob(pattern, recursive=True))
    if not files:
        raise FileNotFoundError(f"未找到手眼标定: {pattern}")
    return Path(files[-1])


def load_handeye(path: Path) -> tuple[np.ndarray, np.ndarray]:
    """JSON: p_base = R @ p_cam + t；orientation = xyzw。"""
    data = json.loads(path.read_text(encoding="utf-8"))
    t = np.array(data["position"], dtype=np.float64)
    qx, qy, qz, qw = [float(x) for x in data["orientation"]]
    # 旋转矩阵（四元数 xyzw）
    x, y, z, w = qx, qy, qz, qw
    R = np.array(
        [
            [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
            [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
            [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
        ],
        dtype=np.float64,
    )
    return R, t


def cam_to_base(p_cam: np.ndarray, R: np.ndarray, t: np.ndarray) -> np.ndarray:
    return R @ np.asarray(p_cam, dtype=np.float64) + t


def _check_xyz(arm: str, pos: list[float], limits: tuple) -> list[str]:
    errs = []
    for i, name in enumerate(("x", "y", "z")):
        lo, hi = limits[i]
        v = pos[i]
        if v < lo - 1e-6 or v > hi + 1e-6:
            errs.append(f"  {arm} {name}={v:+.4f} 不在 [{lo:+.3f}, {hi:+.3f}]")
    return errs


def _send(ws, accid: str, title: str, data: dict, expect: str, timeout: float, do_send: bool) -> bool:
    req = _msg(accid, title, data)
    print(f"\n--- {title} ---")
    print(json.dumps(req, indent=2, ensure_ascii=False))
    if not do_send:
        print("[dry-run] 未发送")
        return True
    ws.send(json.dumps(req))
    resp = _recv_until(ws, expect, req["guid"], timeout)
    if resp is None:
        print(f"[error] 未收到 {expect}", file=sys.stderr)
        return False
    result = (resp.get("data") or {}).get("result")
    print(f"[ok] {expect} result={result}")
    return result == "success"


def fetch_tcp(ws, accid: str, timeout: float) -> dict:
    req = _msg(accid, TITLE_GET_POSE, {})
    ws.send(json.dumps(req))
    resp = _recv_until(ws, TITLE_GET_POSE_RESP, req["guid"], timeout)
    if resp is None:
        raise RuntimeError("未收到 response_get_move_pose")
    d = resp.get("data") or {}
    if d.get("result") != "success":
        raise RuntimeError(f"get_move_pose failed: {d}")
    return {
        "left_position": [float(x) for x in d["left_position"]],
        "left_quat_wxyz": [float(x) for x in d["left_quat"]],
        "right_position": [float(x) for x in d["right_position"]],
        "right_quat_wxyz": [float(x) for x in d["right_quat"]],
    }


def _box_iou(a: dict, b: dict) -> float:
    """两个 {x1,y1,x2,y2} 框的 IoU。"""
    x1 = max(float(a["x1"]), float(b["x1"]))
    y1 = max(float(a["y1"]), float(b["y1"]))
    x2 = min(float(a["x2"]), float(b["x2"]))
    y2 = min(float(a["y2"]), float(b["y2"]))
    if x1 >= x2 or y1 >= y2:
        return 0.0
    inter = (x2 - x1) * (y2 - y1)
    area_a = max(1.0, (float(a["x2"]) - float(a["x1"])) * (float(a["y2"]) - float(a["y1"])))
    area_b = max(1.0, (float(b["x2"]) - float(b["x1"])) * (float(b["y2"]) - float(b["y1"])))
    return inter / (area_a + area_b - inter)


def _match_boxes_stable(
    curr_boxes: list[dict],
    prev_stable: dict[int, dict],
    *,
    iou_threshold: float = 0.3,
) -> dict[int, dict]:
    """IoU 贪心匹配 → 更新连续出现计数。"""
    if not curr_boxes:
        return {}

    new_stable: dict[int, dict] = {}
    used_prev: set[int] = set()

    for cb in curr_boxes:
        best_iou = 0.0
        best_pid = -1
        for pid, info in prev_stable.items():
            if pid in used_prev:
                continue
            iou = _box_iou(info["box"], cb)
            if iou > best_iou:
                best_iou = iou
                best_pid = pid
        if best_iou >= iou_threshold and best_pid >= 0:
            used_prev.add(best_pid)
            new_stable[best_pid] = {
                "count": prev_stable[best_pid]["count"] + 1,
                "box": cb,
            }
        else:
            new_id = max(list(prev_stable.keys()) + [-1]) + 1
            new_stable[new_id] = {"count": 1, "box": cb}

    return new_stable


class YoloVisionSession:
    """保持 YOLO + Kinect 打开，供 loop 反复扫。"""

    def __init__(
        self,
        *,
        yolo_model: str,
        conf: float,
        target_class: str,
        serial: str,
    ):
        import cv2  # noqa: F401
        from lib.camera.depth import get_color_intrinsics
        from lib.camera.kinect import open_kinect
        from lib.vision.yolo import YoloMultiTrackPipeline

        print(f"[vision] Loading YOLO {yolo_model} ...")
        self.pipeline = YoloMultiTrackPipeline(
            model_path=yolo_model,
            tracker_kind="bytetrack",
            conf=conf,
            iou=0.45,
            device="cuda",
            target_classes=[target_class] if target_class else None,
            fps=15,
            imgsz=1280,
            tracker_kwargs={"track_thresh": conf, "track_buffer": 30, "match_thresh": 0.8},
        )
        print(f"[vision] Opening Kinect serial={serial} ...")
        self.k4a = open_kinect(serial=serial, device_id=-1, fps=15, depth=True)
        self.fx, self.fy, self.cx, self.cy = get_color_intrinsics(self.k4a)

    def detect_all(self, settle_frames: int, stable_frames: int = 8) -> list[dict]:
        """返回 [{cam_xyz, area}, ...]；无目标返回 []。

        稳定判定：目标需连续出现 ≥stable_frames 帧才返回。
        ByteTrack 分配 track_id → 直接按 ID 追踪连续性。
        无 track_id 时回退到 IoU 匹配。
        """
        import cv2
        from lib.camera.depth import bbox_to_xyz_camera
        from lib.vision.yolo import filter_tracks_by_raw

        n = max(stable_frames, settle_frames)
        # stability tracking: track_id → {count, box}
        stable_tracker: dict[int, dict] = {}
        prev_boxes: list[dict] = []
        last_stable: list[dict] = []  # 最终稳定目标的结果

        for i in range(n):
            cap = self.k4a.get_capture(timeout=2000)
            if cap is None or cap.color is None:
                continue
            frame_bgr = cv2.cvtColor(cap.color, cv2.COLOR_BGRA2BGR)
            tracked, raw = self.pipeline.process(frame_bgr)
            boxes = filter_tracks_by_raw(tracked, raw, min_iou=0.05, require_raw=False)
            if not boxes:
                stable_tracker.clear()
                print(f"[vision] frame {i}: no box")
                continue

            # ── 稳定性追踪 ──
            has_track_id = any(b.get("track_id") is not None for b in boxes)
            if has_track_id:
                new_stable: dict[int, dict] = {}
                for box in boxes:
                    tid = int(box.get("track_id", -1))
                    if tid < 0:
                        continue
                    if tid in stable_tracker:
                        new_stable[tid] = {
                            "count": stable_tracker[tid]["count"] + 1,
                            "box": box,
                        }
                    else:
                        new_stable[tid] = {"count": 1, "box": box}
                stable_tracker = new_stable
            else:
                # 无 track_id → IoU 匹配
                stable_tracker = _match_boxes_stable(
                    boxes,
                    stable_tracker,
                )

            prev_boxes = list(boxes)

            # 收集稳定 ID
            stable_ids = {iid for iid, info in stable_tracker.items() if info["count"] >= stable_frames}
            if stable_ids:
                print(
                    f"[vision] frame {i}: {len(boxes)} box(es)  "
                    f"stable={len(stable_ids)}/{len(stable_tracker)} "
                    f"(need ≥{stable_frames} frames)"
                )

            # 计算深度（仅稳定目标）
            for box in boxes:
                tid = int(box.get("track_id", -1))
                is_stable = (tid >= 0 and tid in stable_ids) if has_track_id else False
                if not has_track_id:
                    for iid, info in stable_tracker.items():
                        if info["box"] is box and iid in stable_ids:
                            is_stable = True
                            break

                xyz = bbox_to_xyz_camera(
                    box,
                    cap.transformed_depth,
                    self.fx,
                    self.fy,
                    self.cx,
                    self.cy,
                    depth_min=0.1,
                    depth_max=5.0,
                    roi_shrink=0.4,
                    depth_percentile=10.0,
                )
                if xyz is None:
                    continue
                area = float((box["x2"] - box["x1"]) * (box["y2"] - box["y1"]))
                item = {"cam_xyz": xyz, "area": area}
                if is_stable:
                    last_stable.append(item)

            if last_stable:
                print(f"[vision] frame {i}: {len(last_stable)} stable target(s) with depth")
                for j, it in enumerate(last_stable[-3:]):  # 只打印最近几个
                    x, y, z = it["cam_xyz"]
                    print(f"  [{j}] cam=({x:.3f},{y:.3f},{z:.3f}) area={it['area']:.0f}")

        # 去重
        seen = set()
        dedup: list[dict] = []
        for it in reversed(last_stable):
            key = (round(it["cam_xyz"][0], 4), round(it["cam_xyz"][1], 4), round(it["cam_xyz"][2], 4))
            if key not in seen:
                seen.add(key)
                dedup.append(it)
        dedup.reverse()

        if dedup:
            print(f"[vision] stable result: {len(dedup)} target(s) (need ≥{stable_frames} consecutive frames)")
        else:
            print(f"[vision] no stable target (need ≥{stable_frames} consecutive frames, "
                  f"scanned {n} frames)")
        return dedup

    def close(self) -> None:
        self.k4a.stop()


def detect_objects_cam_xyz(
    *,
    yolo_model: str,
    conf: float,
    target_class: str,
    serial: str,
    settle_frames: int,
    stable_frames: int = 8,
) -> list[dict]:
    sess = YoloVisionSession(
        yolo_model=yolo_model,
        conf=conf,
        target_class=target_class,
        serial=serial,
    )
    try:
        return sess.detect_all(settle_frames, stable_frames=stable_frames)
    finally:
        sess.close()


def detect_object_cam_xyz(
    *,
    yolo_model: str,
    conf: float,
    target_class: str,
    serial: str,
    settle_frames: int,
) -> tuple[float, float, float]:
    """兼容 once：多目标里取面积最大的一个。"""
    items = detect_objects_cam_xyz(
        yolo_model=yolo_model,
        conf=conf,
        target_class=target_class,
        serial=serial,
        settle_frames=settle_frames,
    )
    if not items:
        raise RuntimeError("未检测到有效目标 XYZ（检查 YOLO 类别 / 深度 / Kinect）")
    best = max(items, key=lambda d: d["area"])
    return tuple(best["cam_xyz"])  # type: ignore[return-value]


def run_vision_preview(
    *,
    yolo_model: str,
    conf: float,
    target_class: str,
    serial: str,
    handeye_path: Path | None,
    grasp_offset: list[float],
    display_width: int = 960,
) -> int:
    """仅预览识别：开窗口，绝不发运动。按 q 退出。"""
    import cv2
    from PIL import Image, ImageDraw

    from tool.detect.detect_by_text import sanitize_boxes
    from run.detect.vlm_2d import TkLiveViewer, box_center, load_cjk_font, tkinter_available
    from lib.camera.depth import bbox_to_xyz_camera, get_color_intrinsics
    from lib.camera.kinect import open_kinect
    from lib.vision.yolo import YoloMultiTrackPipeline, box_display_label, filter_tracks_by_raw

    if not tkinter_available():
        print("[error] 无显示环境（DISPLAY），无法 --preview", file=sys.stderr)
        return 1

    R = t = None
    if handeye_path is not None:
        R, t = load_handeye(handeye_path)
        print(f"[preview] handeye={handeye_path}")

    print(f"[preview] Loading YOLO {yolo_model} ...")
    pipeline = YoloMultiTrackPipeline(
        model_path=yolo_model,
        tracker_kind="bytetrack",
        conf=conf,
        iou=0.45,
        device="cuda",
        target_classes=[target_class] if target_class else None,
        fps=15,
        imgsz=1280,
        tracker_kwargs={"track_thresh": conf, "track_buffer": 90, "match_thresh": 0.8},
    )
    print(f"[preview] Opening Kinect serial={serial} ...（不会控制机器人）")
    k4a = open_kinect(serial=serial, device_id=-1, fps=15, depth=True)
    fx, fy, cx, cy = get_color_intrinsics(k4a)
    font = load_cjk_font(16)
    viewer = TkLiveViewer("YOLO grasp preview (q=quit)", lambda: None, display_width)
    print("[preview] 窗口显示识别框 + cam/base XYZ；按 q 退出。手臂不会动。")

    try:
        while not viewer.should_quit():
            cap = k4a.get_capture(timeout=1000)
            if cap is None or cap.color is None:
                viewer.pump_events()
                continue
            frame_bgr = cv2.cvtColor(cap.color, cv2.COLOR_BGRA2BGR)
            tracked, raw = pipeline.process(frame_bgr)
            boxes = filter_tracks_by_raw(tracked, raw, min_iou=0.05, require_raw=False)
            h, w = frame_bgr.shape[:2]
            boxes = sanitize_boxes(boxes, w, h)

            frame_rgb = Image.fromarray(cv2.cvtColor(frame_bgr, cv2.COLOR_BGR2RGB))
            draw = ImageDraw.Draw(frame_rgb)
            draw.text((10, 8), "PREVIEW only — no robot motion | q: quit", fill=(255, 220, 0), font=font)

            for box in boxes:
                x1, y1, x2, y2 = int(box["x1"]), int(box["y1"]), int(box["x2"]), int(box["y2"])
                draw.rectangle((x1, y1, x2, y2), outline=(0, 255, 0), width=3)
                draw.text((x1, max(0, y1 - 20)), box_display_label(box), fill=(0, 255, 0), font=font)
                xyz = bbox_to_xyz_camera(
                    box,
                    cap.transformed_depth,
                    fx,
                    fy,
                    cx,
                    cy,
                    depth_min=0.1,
                    depth_max=5.0,
                    roi_shrink=0.4,
                    depth_percentile=10.0,
                )
                cy_px = min(h - 4, y2 + 4)
                if xyz is None:
                    draw.text((x1, cy_px), "cam XYZ: n/a", fill=(255, 140, 0), font=font)
                else:
                    line = f"cam ({xyz[0]:.3f},{xyz[1]:.3f},{xyz[2]:.3f})"
                    if R is not None and t is not None:
                        base = cam_to_base(np.array(xyz), R, t) + np.array(grasp_offset, dtype=np.float64)
                        line += f"  base ({base[0]:.3f},{base[1]:.3f},{base[2]:.3f})"
                    draw.text((x1, cy_px), line, fill=(0, 255, 255), font=font)
                    cpx, cpy = box_center(box)
                    r = 5
                    draw.ellipse((cpx - r, cpy - r, cpx + r, cpy + r), fill=(255, 255, 0))

            viewer.show(frame_rgb)
            viewer.pump_events()
    finally:
        k4a.stop()
        viewer.close()
    print("[preview] 已退出（未发送任何控制指令）")
    return 0


def parse_args() -> argparse.Namespace:
    from lib.grasp.params import DEFAULT_PARAMS, flat_defaults, load_grasp_params

    pre = argparse.ArgumentParser(add_help=False)
    pre.add_argument(
        "--params",
        type=Path,
        default=DEFAULT_PARAMS,
        help="参数 JSON（默认 tool/grasp_params.json）",
    )
    pre_args, remaining = pre.parse_known_args()
    try:
        cfg = load_grasp_params(pre_args.params)
        defaults = flat_defaults(cfg, "yolo")
    except Exception as exc:
        print(f"[warn] 读取参数文件失败 ({exc})，使用内置默认", file=sys.stderr)
        defaults = {}

    p = argparse.ArgumentParser(
        description="YOLO→手眼→MoveP 一次抓取（默认 dry-run；参数见 --params）",
        parents=[pre],
    )
    p.set_defaults(**defaults)
    p.add_argument("--ip", default=defaults.get("ip", "10.192.1.2"))
    p.add_argument("--port", type=int, default=int(defaults.get("port", 5000)))
    p.add_argument("--accid", default=defaults.get("accid", "DACH_TRON2A_130"))
    p.add_argument("--timeout", type=float, default=float(defaults.get("timeout", 15.0)))
    p.add_argument("--home-json", type=Path, default=defaults.get("home_json", DEFAULT_HOME_JSON))
    p.add_argument("--handeye-json", type=Path, default=defaults.get("handeye_json"))
    p.add_argument("--yolo", default=defaults.get("yolo", DEFAULT_YOLO))
    p.add_argument("--class-name", default=defaults.get("class_name", "mouse"))
    p.add_argument("--conf", type=float, default=float(defaults.get("conf", 0.15)))
    p.add_argument("--kinect-serial", default=defaults.get("kinect_serial", "000030413612"))
    p.add_argument("--settle-frames", type=int, default=int(defaults.get("settle_frames", 12)))
    p.add_argument(
        "--stable-frames",
        type=int,
        default=int(defaults.get("stable_frames", 8)),
        help="目标需连续出现此帧数才视为稳定、允许抓取；≤settle_frames",
    )
    # 分段时间（来自参数文件；可用 --movej-time / --movep-time 一键覆盖）
    p.add_argument("--time-movej-to-home", type=float, default=float(defaults.get("time_movej_to_home", 5.0)))
    p.add_argument("--time-movep-y-align", type=float, default=float(defaults.get("time_movep_y_align", 5.0)))
    p.add_argument("--time-movep-grasp", type=float, default=float(defaults.get("time_movep_grasp", 5.0)))
    p.add_argument(
        "--time-movej-via-after-grasp",
        type=float,
        default=float(
            defaults.get(
                "time_movej_via_after_grasp",
                defaults.get("time_movej_home_after_grasp", 5.0),
            )
        ),
    )
    p.add_argument("--time-movej-to-drop", type=float, default=float(defaults.get("time_movej_to_drop", 5.0)))
    p.add_argument("--time-movej-to-via", type=float, default=float(defaults.get("time_movej_to_via", 5.0)))
    p.add_argument(
        "--time-movej-home-after-drop",
        type=float,
        default=float(defaults.get("time_movej_home_after_drop", 5.0)),
    )
    p.add_argument("--movej-time", type=float, default=None, help="兼容：覆盖所有 MoveJ 段时间")
    p.add_argument("--movep-time", type=float, default=None, help="兼容：覆盖所有 MoveP 段时间")
    p.add_argument("--grasp-offset-base", default=defaults.get("grasp_offset_base", "0,0,0"))
    p.add_argument(
        "--right-z-min",
        type=float,
        default=defaults.get("right_z_min"),
        help="右臂 base Z 下限(米)，低于则钳位；默认来自 grasp_params.approach.right_z_min_m",
    )
    p.add_argument("--mock-xyz-base", default=defaults.get("mock_xyz_base"))
    p.add_argument(
        "--y-first",
        action=argparse.BooleanOptionalAction,
        default=bool(defaults.get("y_first", True)),
    )
    p.add_argument("--approach-y-eps", type=float, default=float(defaults.get("approach_y_eps", 0.02)))
    p.add_argument(
        "--x-standoff-m",
        type=float,
        default=float(defaults.get("x_standoff_m", 0.0)),
        help="可选 X 后退；默认 0=Y 对齐保持当前 X（与 once 相同）",
    )
    p.add_argument(
        "--movep-reach-eps",
        type=float,
        default=float(defaults.get("movep_reach_eps_m", 0.035)),
        help="MoveP 到位判定误差(米)；未到位则不闭爪并跳过",
    )
    p.add_argument("--skip-home", action="store_true", default=bool(defaults.get("skip_home", False)))
    p.add_argument(
        "--skip-return-home",
        action="store_true",
        default=bool(defaults.get("skip_return_home", False)),
    )
    p.add_argument("--skip-drop", action="store_true", default=bool(defaults.get("skip_drop", False)))
    p.add_argument("--skip-via", action="store_true", default=bool(defaults.get("skip_via", False)))
    p.add_argument("--open-pct", type=float, default=float(defaults.get("open_pct", 80.0)))
    p.add_argument("--close-pct", type=float, default=float(defaults.get("close_pct", 0.0)))
    p.add_argument("--claw-speed", type=float, default=float(defaults.get("claw_speed", 50.0)))
    p.add_argument("--claw-force", type=float, default=float(defaults.get("claw_force", 50.0)))
    p.add_argument(
        "--hold-after-grasp",
        type=float,
        default=float(defaults.get("hold_after_grasp", 1.0)),
    )
    p.add_argument("--preview", action="store_true", default=bool(defaults.get("preview", False)))
    p.add_argument(
        "--loop",
        action=argparse.BooleanOptionalAction,
        default=bool(defaults.get("loop", False)),
        help="连续识别抓取（近→远）；见 grasp_params.loop",
    )
    p.add_argument(
        "--sort-by",
        choices=("base_xy", "base_x"),
        default=str(defaults.get("sort_by", "base_xy")),
    )
    p.add_argument(
        "--rescan-each-grasp",
        action=argparse.BooleanOptionalAction,
        default=bool(defaults.get("rescan_each_grasp", True)),
        help="loop 模式下强制 true（每次抓后重新识别），忽略此参数",
    )
    p.add_argument("--idle-sec", type=float, default=float(defaults.get("idle_sec", 2.0)))
    p.add_argument(
        "--exit-when-empty",
        action=argparse.BooleanOptionalAction,
        default=bool(defaults.get("exit_when_empty", False)),
    )
    p.add_argument(
        "--max-grasps",
        type=int,
        default=defaults.get("max_grasps"),
        help="最多抓几次后退出；默认不限制",
    )
    p.add_argument("--yes", action="store_true", help="真机发送（默认不发）")
    p.add_argument("--dry-run", action="store_true", help="强制只打印")
    args = p.parse_args(remaining)

    if args.movej_time is not None:
        t = float(args.movej_time)
        args.time_movej_to_home = t
        args.time_movej_via_after_grasp = t
        args.time_movej_to_drop = t
        args.time_movej_to_via = t
        args.time_movej_home_after_drop = t
    if args.movep_time is not None:
        t = float(args.movep_time)
        args.time_movep_y_align = t
        args.time_movep_grasp = t
    args.params = pre_args.params
    print(f"[params] {Path(args.params).resolve()}")
    return args


def main() -> int:
    args = parse_args()

    if args.preview:
        if args.yes:
            print("[info] --preview 下忽略 --yes，绝不会发控制指令")
        if args.mock_xyz_base:
            print("[error] --preview 与 --mock-xyz-base 不能同用", file=sys.stderr)
            return 1
        offset = [float(x) for x in args.grasp_offset_base.split(",")]
        if len(offset) != 3:
            print("[error] --grasp-offset-base 需要 3 个数", file=sys.stderr)
            return 1
        try:
            handeye_path = args.handeye_json or _latest_handeye(DEFAULT_HANDEYE_GLOB)
        except FileNotFoundError as exc:
            print(f"[warn] {exc}；预览仍显示 cam XYZ，无 base")
            handeye_path = None
        return run_vision_preview(
            yolo_model=args.yolo,
            conf=args.conf,
            target_class=args.class_name,
            serial=args.kinect_serial,
            handeye_path=handeye_path,
            grasp_offset=offset,
        )

    do_send = bool(args.yes) and not args.dry_run
    if not args.yes and not args.dry_run:
        print("[info] 未加 --yes，自动 dry-run（不会发运动/夹爪指令）")
        args.dry_run = True
    if do_send:
        print("⚠️  --yes：将连接机器人并发送 MoveJ / MoveP / 夹爪指令。确认急停可达。")
    else:
        print("[info] dry-run：可跑视觉，但不发送任何控制指令")

    cfg = json.loads(args.home_json.expanduser().read_text(encoding="utf-8"))
    # 兼容旧字段 joint_14
    home_joint = cfg.get("home_joint_14") or cfg.get("joint_14")
    drop_joint = cfg.get("drop_joint_14")
    via_joint = cfg.get("via_joint_14")

    def _need14(name: str, vals) -> list[float]:
        if vals is None or len(vals) != 14:
            raise ValueError(f"{name} 必须 14 维")
        return [float(x) for x in vals]

    try:
        if home_joint is None:
            raise ValueError("缺少 home_joint_14")
        home_joint = _need14("home_joint_14", home_joint)
        if drop_joint is not None:
            drop_joint = _need14("drop_joint_14", drop_joint)
        elif not args.skip_drop and not args.skip_return_home:
            raise ValueError("JSON 缺少 drop_joint_14（丢包裹点）")
        if via_joint is not None:
            via_joint = _need14("via_joint_14", via_joint)
        elif not args.skip_return_home:
            raise ValueError("JSON 缺少 via_joint_14（抓后/丢后中转点）")
    except ValueError as exc:
        print(f"[error] {exc}", file=sys.stderr)
        return 1
    grasp_q = _norm_quat_wxyz([float(x) for x in cfg["grasp_quat_wxyz"]])
    left_fb = cfg.get("left_hold_fallback") or {}

    offset = [float(x) for x in args.grasp_offset_base.split(",")]
    if len(offset) != 3:
        print("[error] --grasp-offset-base 需要 3 个数", file=sys.stderr)
        return 1

    from lib.grasp.executor import execute_one_grasp
    from lib.grasp.targets import plan_and_rank_targets

    titles = {
        "movej": TITLE_MOVEJ,
        "movej_resp": TITLE_MOVEJ_RESP,
        "movep": TITLE_MOVEP,
        "movep_resp": TITLE_MOVEP_RESP,
        "claw": TITLE_CLAW_SET,
        "claw_resp": TITLE_CLAW_SET_RESP,
    }

    def parse_mock_bases(raw: str) -> list[list[float]]:
        """支持 'x,y,z' 或分号分隔多目标。"""
        parts = [p.strip() for p in raw.replace("|", ";").split(";") if p.strip()]
        out: list[list[float]] = []
        for p in parts:
            nums = [float(x) for x in p.split(",")]
            if len(nums) != 3:
                raise ValueError(f"mock 目标需要 3 个数: {p}")
            out.append(nums)
        return out

    R = t = None
    vision_sess: YoloVisionSession | None = None
    mock_queue: list[list[float]] | None = None

    if args.mock_xyz_base:
        try:
            mock_queue = parse_mock_bases(args.mock_xyz_base)
        except ValueError as exc:
            print(f"[error] {exc}", file=sys.stderr)
            return 1
        print(f"[vision] mock {len(mock_queue)} base target(s)")
    else:
        handeye_path = args.handeye_json or _latest_handeye(DEFAULT_HANDEYE_GLOB)
        print(f"[handeye] {handeye_path}")
        R, t = load_handeye(handeye_path)
        if args.loop:
            vision_sess = YoloVisionSession(
                yolo_model=args.yolo,
                conf=args.conf,
                target_class=args.class_name,
                serial=args.kinect_serial,
            )

    def scan_planned():
        """识别 → 手眼 → 限位 → 近→远。"""
        if mock_queue is not None:
            bases = list(mock_queue)
            cams = [None] * len(bases)
            areas = [1.0] * len(bases)
            # once：mock 只取第一个；loop：全用
            if not args.loop:
                bases, cams, areas = bases[:1], cams[:1], areas[:1]
        else:
            if vision_sess is not None:
                items = vision_sess.detect_all(args.settle_frames, stable_frames=args.stable_frames)
            else:
                items = detect_objects_cam_xyz(
                    yolo_model=args.yolo,
                    conf=args.conf,
                    target_class=args.class_name,
                    serial=args.kinect_serial,
                    settle_frames=args.settle_frames,
                    stable_frames=args.stable_frames,
                )
            if not items:
                return []
            if not args.loop:
                items = [max(items, key=lambda d: d["area"])]
            bases = []
            cams = []
            areas = []
            assert R is not None and t is not None
            for it in items:
                cam = it["cam_xyz"]
                base = cam_to_base(np.array(cam), R, t)
                bases.append(base.tolist())
                cams.append(cam)
                areas.append(float(it["area"]))
                print(
                    f"[handeye] cam {tuple(round(float(x), 4) for x in cam)} → "
                    f"base {tuple(round(float(x), 4) for x in base)}"
                )
        planned = plan_and_rank_targets(
            bases,
            offset=offset,
            right_z_min=args.right_z_min,
            check_xyz=_check_xyz,
            ws_right=WS_RIGHT,
            sort_by=str(args.sort_by),
            cam_xyz_list=cams,
            areas=areas,
        )
        for i, pt in enumerate(planned):
            print(f"[rank] #{i} dist={pt.dist_xy:.3f} xyz={pt.xyz}")
        return planned

    url = f"ws://{args.ip}:{args.port}"
    ws = None

    if do_send:
        print(f"[info] connect {url}")
        ws = websocket.create_connection(url, timeout=args.timeout)

    try:
        # 1) MoveJ → home（仅首轮）
        if not args.skip_home:
            t_home = float(args.time_movej_to_home)
            print(f"[plan] MoveJ → home  time={t_home}s")
            ok = _send(
                ws,
                args.accid,
                TITLE_MOVEJ,
                {"time": t_home, "joint": home_joint},
                TITLE_MOVEJ_RESP,
                args.timeout,
                do_send,
            )
            if do_send and not ok:
                return 2
            if do_send:
                time.sleep(t_home + 0.5)

        if do_send and ws is not None:
            tcp = fetch_tcp(ws, args.accid, args.timeout)
            left_p = tcp["left_position"]
            left_q = _norm_quat_wxyz(tcp["left_quat_wxyz"])
            print(f"[hold] LEFT from robot xyz={left_p} quat={left_q}")
        else:
            left_p = [float(x) for x in left_fb["position"]]
            left_q = _norm_quat_wxyz([float(x) for x in left_fb["quat_wxyz"]])
            print(f"[hold] LEFT fallback xyz={left_p} quat={left_q}")

        errs_l = _check_xyz("LEFT", left_p, WS_LEFT)
        if errs_l:
            print("[warn] 左手 hold 位姿越界（MoveP 可能空成功）：")
            print("\n".join(errs_l))

        left_hold_joint = list(home_joint)
        print("[hold] LEFT joints locked to home (后续 MoveJ 仅动右臂)")

        if args.loop:
            print(
                f"[loop] on  sort={args.sort_by}  "
                f"stable_frames={args.stable_frames}  settle={args.settle_frames}  "
                f"idle={args.idle_sec}s  max_grasps={args.max_grasps}"
            )

        grasp_n = 0
        while True:
            try:
                planned = scan_planned()
            except RuntimeError as exc:
                print(f"[vision] {exc}")
                planned = []

            if not planned:
                if not args.loop or args.exit_when_empty:
                    print("[done] 无可用目标，结束" + ("（dry-run）" if not do_send else ""))
                    return 0 if grasp_n else 3
                print(f"[loop] 无目标，{args.idle_sec}s 后重试 …")
                time.sleep(max(0.1, float(args.idle_sec)))
                continue

            # loop 模式：每次只抓最近的一个目标，抓完强制重新识别
            batch = planned[:1]
            if not args.loop:
                batch = planned[:1]

            any_ok = False
            for pt in batch:
                print(
                    f"\n[grasp] #{grasp_n + 1} xyz={pt.xyz} dist={pt.dist_xy:.3f} "
                    f"quat={grasp_q}"
                )
                print("[loop] 开始抓取动作 → 完成后将重新识别")
                rc = execute_one_grasp(
                    ws=ws,
                    args=args,
                    do_send=do_send,
                    target_xyz=pt.xyz,
                    grasp_q=grasp_q,
                    left_p=left_p,
                    left_q=left_q,
                    left_hold_joint=left_hold_joint,
                    home_joint=home_joint,
                    via_joint=via_joint,
                    drop_joint=drop_joint,
                    send_fn=_send,
                    fetch_tcp_fn=fetch_tcp if do_send else None,
                    check_xyz_fn=_check_xyz,
                    ws_right=WS_RIGHT,
                    titles=titles,
                )
                if rc == 4:
                    print("[skip] 已跳过本目标 → 重新识别")
                    break
                if rc != 0:
                    return rc
                any_ok = True
                grasp_n += 1
                print("[loop] 抓取动作完成 → 重新识别")
                if mock_queue is not None and args.loop and mock_queue:
                    bi = min(
                        range(len(mock_queue)),
                        key=lambda j: sum(
                            (mock_queue[j][k] - pt.base_raw[k]) ** 2 for k in range(3)
                        ),
                    )
                    mock_queue.pop(bi)
                if args.max_grasps is not None and grasp_n >= int(args.max_grasps):
                    print(f"\n[done] 已达 max_grasps={args.max_grasps}")
                    return 0
                # 抓完一个 → break 出 for，回到 while 顶部重新 scan_planned
                break

            if not args.loop:
                print("\n[done] 流程结束" + ("（dry-run）" if not do_send else ""))
                return 0
            if mock_queue is not None and not mock_queue:
                print("\n[done] mock 目标已抓完")
                return 0
            if not any_ok:
                print(
                    f"[loop] 本轮目标均跳过/无效，{args.idle_sec}s 后重新识别 …"
                )
                time.sleep(max(0.1, float(args.idle_sec)))
    except KeyboardInterrupt:
        print("\n[done] Ctrl+C，退出循环")
        return 0
    finally:
        if vision_sess is not None:
            vision_sess.close()
        if ws is not None:
            ws.close()


if __name__ == "__main__":
    raise SystemExit(main())
