#!/usr/bin/env python3
"""YOLO 3D 一次抓取（新管线，不修改 detect_kinect_live_yolo_3d.py）。

流程：
  1) MoveJ 双臂 → 预设初始关节
  2) 张开右手爪；左手此后关节/TCP 保持初始
  3) Kinect + YOLO 测目标相机系 XYZ → 手眼 → base_Link
  4) MoveP：右手 → 目标点 + 固定抓取姿态；左手保持初始 TCP
  5) 闭合右手爪
  6) MoveJ 双臂回初始；张开右手爪

⚠️  默认 dry-run，绝不自动真机。真机须你本人加 --yes（本仓库代理不得代发）。

示例：
  bash tool/yolo_grasp.sh
  bash tool/yolo_grasp.sh --mock-xyz-base 0.54,-0.31,-0.35
  bash tool/yolo_grasp.sh --yes   # 仅你自己手动加
"""
from __future__ import annotations

import argparse
import json
import sys
import time
import uuid
from pathlib import Path

import numpy as np

_EMB = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(_EMB / "lib"))
import emb_path  # noqa: F401

try:
    import websocket
except ImportError:
    print("pip install websocket-client", file=sys.stderr)
    raise

# ── 默认配置（可用 CLI 覆盖）──────────────────────────────────────────────
DEFAULT_HOME_JSON = _EMB / "tool" / "yolo_grasp_home.json"
DEFAULT_YOLO = "/home/bbncf305/models/yolo/yolov8s.pt"
DEFAULT_HANDEYE_GLOB = str(_EMB / "calibration" / "handeye" / "**" / "*_calibration.json")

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


def detect_object_cam_xyz(
    *,
    yolo_model: str,
    conf: float,
    target_class: str,
    serial: str,
    settle_frames: int,
) -> tuple[float, float, float]:
    """单次取流检测，返回相机光学系 XYZ（米）。"""
    import cv2
    from kinect_depth_utils import bbox_to_xyz_camera, get_color_intrinsics
    from kinect_utils import open_kinect
    from yolo_multitrack import YoloMultiTrackPipeline, filter_tracks_by_raw

    print(f"[vision] Loading YOLO {yolo_model} ...")
    pipeline = YoloMultiTrackPipeline(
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
    k4a = open_kinect(serial=serial, device_id=-1, fps=15, depth=True)
    fx, fy, cx, cy = get_color_intrinsics(k4a)
    try:
        best = None
        for i in range(max(8, settle_frames)):
            cap = k4a.get_capture(timeout=2000)
            if cap is None or cap.color is None:
                continue
            frame_bgr = cv2.cvtColor(cap.color, cv2.COLOR_BGRA2BGR)
            tracked, raw = pipeline.process(frame_bgr)
            boxes = filter_tracks_by_raw(tracked, raw, min_iou=0.05, require_raw=False)
            if not boxes:
                print(f"[vision] frame {i}: no box")
                continue
            # 取面积最大框
            box = max(boxes, key=lambda b: (b["x2"] - b["x1"]) * (b["y2"] - b["y1"]))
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
            if xyz is None:
                print(f"[vision] frame {i}: depth n/a")
                continue
            best = xyz
            print(f"[vision] frame {i}: cam XYZ=({xyz[0]:.3f},{xyz[1]:.3f},{xyz[2]:.3f})")
        if best is None:
            raise RuntimeError("未检测到有效目标 XYZ（检查 YOLO 类别 / 深度 / Kinect）")
        return best
    finally:
        k4a.stop()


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

    from detect_by_text import sanitize_boxes
    from detect_kinect_live import TkLiveViewer, box_center, load_cjk_font, tkinter_available
    from kinect_depth_utils import bbox_to_xyz_camera, get_color_intrinsics
    from kinect_utils import open_kinect
    from yolo_multitrack import YoloMultiTrackPipeline, box_display_label, filter_tracks_by_raw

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
    p = argparse.ArgumentParser(description="YOLO→手眼→MoveP 一次抓取（默认 dry-run）")
    p.add_argument("--ip", default="10.192.1.2")
    p.add_argument("--port", type=int, default=5000)
    p.add_argument("--accid", default="DACH_TRON2A_130")
    p.add_argument("--timeout", type=float, default=15.0)
    p.add_argument("--home-json", type=Path, default=DEFAULT_HOME_JSON)
    p.add_argument("--handeye-json", type=Path, default=None, help="手眼标定 JSON；默认取最新")
    p.add_argument("--yolo", default=DEFAULT_YOLO)
    p.add_argument("--class-name", default="mouse")
    p.add_argument("--conf", type=float, default=0.15)
    p.add_argument("--kinect-serial", default="000030413612")
    p.add_argument("--settle-frames", type=int, default=12)
    p.add_argument("--movej-time", type=float, default=5.0)
    p.add_argument("--movep-time", type=float, default=5.0)
    p.add_argument(
        "--grasp-offset-base",
        default="0,0,0",
        help="叠加到 base 目标 XYZ（米），如抓偏可调 0,0,0.02",
    )
    p.add_argument(
        "--mock-xyz-base",
        default=None,
        help="跳过视觉，直接用 base_Link XYZ，如 0.54,-0.31,-0.35",
    )
    p.add_argument("--skip-home", action="store_true", help="跳过初始 MoveJ（已在初始姿时用）")
    p.add_argument("--skip-return", action="store_true", help="抓完不回初始")
    p.add_argument("--open-pct", type=float, default=80.0, help="张开开口度 0-100")
    p.add_argument("--close-pct", type=float, default=0.0, help="闭合开口度")
    p.add_argument("--claw-speed", type=float, default=50.0)
    p.add_argument("--claw-force", type=float, default=50.0)
    p.add_argument("--hold-after-grasp", type=float, default=1.0)
    p.add_argument(
        "--preview",
        action="store_true",
        help="仅开窗口看识别效果，不发运动/夹爪；按 q 退出",
    )
    p.add_argument("--yes", action="store_true", help="真机发送（默认不发）")
    p.add_argument("--dry-run", action="store_true", help="强制只打印")
    return p.parse_args()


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

    home = json.loads(args.home_json.expanduser().read_text(encoding="utf-8"))
    joint_14 = [float(x) for x in home["joint_14"]]
    if len(joint_14) != 14:
        print("[error] home joint_14 必须 14 维", file=sys.stderr)
        return 1
    grasp_q = _norm_quat_wxyz([float(x) for x in home["grasp_quat_wxyz"]])
    left_fb = home.get("left_hold_fallback") or {}

    offset = [float(x) for x in args.grasp_offset_base.split(",")]
    if len(offset) != 3:
        print("[error] --grasp-offset-base 需要 3 个数", file=sys.stderr)
        return 1

    # ── 视觉 / mock ─────────────────────────────────────────────────────
    if args.mock_xyz_base:
        base_xyz = np.array([float(x) for x in args.mock_xyz_base.split(",")], dtype=np.float64)
        if base_xyz.shape != (3,):
            print("[error] --mock-xyz-base 需要 3 个数", file=sys.stderr)
            return 1
        print(f"[vision] mock base XYZ={base_xyz.tolist()}")
    else:
        handeye_path = args.handeye_json or _latest_handeye(DEFAULT_HANDEYE_GLOB)
        print(f"[handeye] {handeye_path}")
        R, t = load_handeye(handeye_path)
        cam_xyz = detect_object_cam_xyz(
            yolo_model=args.yolo,
            conf=args.conf,
            target_class=args.class_name,
            serial=args.kinect_serial,
            settle_frames=args.settle_frames,
        )
        base_xyz = cam_to_base(np.array(cam_xyz), R, t)
        print(
            f"[handeye] cam {tuple(round(x, 4) for x in cam_xyz)} → "
            f"base {tuple(round(float(x), 4) for x in base_xyz)}"
        )

    target_xyz = (base_xyz + np.array(offset, dtype=np.float64)).tolist()
    print(f"[plan] RIGHT grasp xyz={target_xyz} quat_wxyz={grasp_q}")

    errs = _check_xyz("RIGHT", target_xyz, WS_RIGHT)
    if errs:
        print("[error] 右手目标超出 MoveP 工作空间：", file=sys.stderr)
        print("\n".join(errs), file=sys.stderr)
        return 3

    url = f"ws://{args.ip}:{args.port}"
    ws = None

    if do_send:
        print(f"[info] connect {url}")
        ws = websocket.create_connection(url, timeout=args.timeout)

    try:
        # 1) MoveJ home
        if not args.skip_home:
            ok = _send(
                ws,
                args.accid,
                TITLE_MOVEJ,
                {"time": float(args.movej_time), "joint": joint_14},
                TITLE_MOVEJ_RESP,
                args.timeout,
                do_send,
            )
            if do_send and not ok:
                return 2
            if do_send:
                time.sleep(args.movej_time + 0.5)

        # 左手 hold TCP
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

        # 2) open right claw
        claw_open = {
            "right_opening": float(args.open_pct),
            "right_speed": float(args.claw_speed),
            "right_force": float(args.claw_force),
        }
        ok = _send(
            ws,
            args.accid,
            TITLE_CLAW_SET,
            claw_open,
            TITLE_CLAW_SET_RESP,
            args.timeout,
            do_send,
        )
        if do_send and not ok:
            return 2
        if do_send:
            time.sleep(0.8)

        # 3–4) MoveP grasp
        pos14 = list(left_p) + list(left_q) + list(target_xyz) + list(grasp_q)
        ok = _send(
            ws,
            args.accid,
            TITLE_MOVEP,
            {"time": float(args.movep_time), "pos": pos14},
            TITLE_MOVEP_RESP,
            args.timeout,
            do_send,
        )
        if do_send and not ok:
            return 2
        if do_send:
            time.sleep(args.movep_time + 0.5)

        # 5) close
        claw_close = {
            "right_opening": float(args.close_pct),
            "right_speed": float(args.claw_speed),
            "right_force": float(args.claw_force),
        }
        ok = _send(
            ws,
            args.accid,
            TITLE_CLAW_SET,
            claw_close,
            TITLE_CLAW_SET_RESP,
            args.timeout,
            do_send,
        )
        if do_send and not ok:
            return 2
        if do_send:
            time.sleep(max(0.5, args.hold_after_grasp))

        # 6) return MoveJ + open
        if not args.skip_return:
            ok = _send(
                ws,
                args.accid,
                TITLE_MOVEJ,
                {"time": float(args.movej_time), "joint": joint_14},
                TITLE_MOVEJ_RESP,
                args.timeout,
                do_send,
            )
            if do_send and not ok:
                return 2
            if do_send:
                time.sleep(args.movej_time + 0.5)

            ok = _send(
                ws,
                args.accid,
                TITLE_CLAW_SET,
                claw_open,
                TITLE_CLAW_SET_RESP,
                args.timeout,
                do_send,
            )
            if do_send and not ok:
                return 2

        print("\n[done] 流程结束" + ("（dry-run）" if not do_send else ""))
        return 0
    finally:
        if ws is not None:
            ws.close()


if __name__ == "__main__":
    raise SystemExit(main())
