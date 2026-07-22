#!/usr/bin/env python3
"""LocateAnything 3D 抓取（once / 连续 loop，与 yolo_grasp_once 同流程）。

--loop：持续识别；多目标按 base 平面距离近→远抓；继承 Z 限位等保护。

⚠️  默认 dry-run。真机须你本人加 --yes。

示例：
  bash tool/locate_grasp.sh --preview
  bash tool/locate_grasp.sh --loop --mock-xyz-base '0.50,-0.30,-0.35;0.60,-0.25,-0.35'
  bash tool/locate_grasp.sh --loop --yes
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
DEFAULT_MODEL = os.environ.get("LA_MODEL_PATH", str(Path.home() / "eagle" / "eagle_models" / "LocateAnything-3B"))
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


def _make_locate_worker(
    *,
    backend: str,
    model_path: str,
    server_url: str,
    api_key: str,
    vlm_timeout: float,
):
    if backend == "remote":
        from lib.vision.vlm_client import LocateAnythingRemoteClient

        print(f"[vision] remote LocateAnything {server_url}")
        worker = LocateAnythingRemoteClient(
            server_url, timeout=vlm_timeout, api_key=api_key or None
        )
        try:
            health = worker.health()
            print(f"[vision] remote health: {health}")
        except Exception as exc:
            worker.close()
            raise RuntimeError(f"无法连接远程 LocateAnything: {exc}") from exc
        return worker

    from lib.vision.vlm import LocateAnythingWorker

    print(f"[vision] Loading LocateAnything {model_path} ...")
    t0 = time.time()
    worker = LocateAnythingWorker(model_path)
    print(f"[vision] model ready in {time.time() - t0:.1f}s")
    return worker


def _create_grasp_tracker(cfg: dict | None):
    """none | ostrack | csrt；失败返回 None（降级为复用 VLM 框）。"""
    cfg = cfg or {}
    kind = str(cfg.get("kind", "none")).strip().lower()
    if kind in ("", "none", "off", "false", "0"):
        return None
    if kind == "csrt":
        try:
            from run.detect.vlm_2d import BoxTrackerManager

            print("[vision] tracker=CSRT")
            return BoxTrackerManager()
        except Exception as exc:
            print(f"[warn] CSRT 不可用: {exc}")
            return None
    if kind == "ostrack":
        try:
            import os
            from lib.vision.ostrack import OSTrackTrackerManager

            path = os.path.expanduser(str(cfg.get("ostrack_path", "~/OSTrack")))
            ckpt = str(cfg.get("checkpoint", "") or "").strip() or None
            mgr = OSTrackTrackerManager(
                config=str(cfg.get("config", "vitb_256_mae_ce_32x4_ep300")),
                checkpoint=ckpt,
                device=str(cfg.get("device", "cuda")),
                ostrack_path=path,
                lazy_load=True,
            )
            print(f"[vision] tracker=OSTrack path={path}")
            return mgr
        except Exception as exc:
            print(f"[warn] OSTrack 不可用，降级复用 VLM 框: {exc}")
            return None
    print(f"[warn] 未知 tracker={kind!r}，用 none")
    return None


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
    """IoU 贪心匹配 → 更新连续出现计数。

    prev_stable: {identity: {count, box}}
    返回: {identity: {count, box}} 更新后的稳定追踪
    """
    if not curr_boxes:
        return {}

    new_stable: dict[int, dict] = {}
    used_prev: set[int] = set()

    # 当前每个 box 找上一帧最佳 IoU 匹配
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
            # 新出现的目标
            new_id = max(list(prev_stable.keys()) + [-1]) + 1
            new_stable[new_id] = {"count": 1, "box": cb}

    return new_stable


class LocateVisionSession:
    """保持 LocateAnything + Kinect 打开，供 loop 反复扫。"""

    def __init__(
        self,
        *,
        text: str,
        mode: str,
        backend: str,
        model_path: str,
        server_url: str,
        api_key: str,
        vlm_timeout: float,
        infer_scale: float,
        serial: str,
        tracker_cfg: dict | None = None,
    ):
        from lib.camera.depth import get_color_intrinsics
        from lib.camera.kinect import open_kinect

        self.text = text
        self.mode = mode
        self.infer_scale = infer_scale
        self.worker = _make_locate_worker(
            backend=backend,
            model_path=model_path,
            server_url=server_url,
            api_key=api_key,
            vlm_timeout=vlm_timeout,
        )
        print(f"[vision] Opening Kinect serial={serial} ...")
        self.k4a = open_kinect(serial=serial, device_id=-1, fps=15, depth=True)
        self.fx, self.fy, self.cx, self.cy = get_color_intrinsics(self.k4a)
        self.last_depth = None
        self.last_frame_rgb = None
        self.last_frame_bgr = None
        self.last_boxes: list = []
        self.tracker = None
        self.tracker_label = "none"
        self._tracker_cfg = tracker_cfg or {"kind": "none"}
        kind = str(self._tracker_cfg.get("kind", "none")).strip().lower()
        if kind not in ("", "none", "off", "false", "0"):
            self.tracker = _create_grasp_tracker(self._tracker_cfg)
            if self.tracker is not None:
                self.tracker_label = getattr(self.tracker, "label", kind)

    def detect_all(self, settle_frames: int, *, reuse_tracker: bool = False, stable_frames: int = 8) -> list[dict]:
        """返回 [{cam_xyz, area, box}, ...]；无目标返回 []。

        首帧 VLM；若开了 OSTrack，后续 settle 帧用 tracker 更新框再刷深度。

        reuse_tracker=True：跳过 VLM，只用 tracker 跟踪。
        仅当 tracker 活跃且有上一轮框时有效；否则自动退回 VLM。

        稳定判定：目标需连续出现 ≥stable_frames 帧才返回。
        tracker 活跃时按列表位置匹配身份；否则用 IoU 匹配。
        """
        import cv2
        from PIL import Image

        from tool.detect.detect_video import infer_boxes
        from lib.camera.depth import bbox_to_xyz_camera

        n = max(stable_frames, settle_frames)
        boxes: list = []
        tracked = False
        stable_tracker: dict[int, dict] = {}  # identity → {count, box}
        last_stable: list[dict] = []  # 最终稳定目标的结果

        # reuse_tracker：跳过 VLM，只用 tracker 跟踪
        skip_vlm = reuse_tracker and self.tracker is not None and self.tracker.active and self.last_boxes
        if skip_vlm:
            boxes = list(self.last_boxes)
            tracked = True
            print(f"[vision] {self.tracker_label} 持续跟踪，跳过 VLM（{len(boxes)} box(es)）")
        for i in range(n):
            cap = self.k4a.get_capture(timeout=2000)
            if cap is None or cap.color is None:
                continue
            self.last_depth = cap.transformed_depth
            frame_bgr = cv2.cvtColor(cap.color, cv2.COLOR_BGRA2BGR)
            self.last_frame_bgr = frame_bgr.copy()
            frame_rgb = Image.fromarray(cv2.cvtColor(frame_bgr, cv2.COLOR_BGR2RGB))
            self.last_frame_rgb = frame_rgb.copy()

            if (i == 0 and not skip_vlm) or (not boxes and not skip_vlm):
                t0 = time.time()
                _, boxes, _, _ = infer_boxes(
                    self.worker, frame_rgb, self.text, self.mode, False, self.infer_scale
                )
                print(
                    f"[vision] infer frame {i}: {len(boxes)} box(es), "
                    f"{(time.time() - t0) * 1000:.0f} ms"
                )
                if boxes and self.tracker is not None:
                    try:
                        self.tracker.reset(frame_bgr, boxes)
                        tracked = True
                        print(f"[vision] {self.tracker_label} reset on {len(boxes)} box(es)")
                    except Exception as exc:
                        print(f"[warn] tracker reset 失败，后续复用 VLM 框: {exc}")
                        tracked = False
            elif tracked and self.tracker is not None:
                try:
                    upd = self.tracker.update(frame_bgr)
                    if upd:
                        boxes = upd
                        ms = getattr(self.tracker, "last_track_ms", 0.0)
                        if i == 1 or i == n - 1:
                            print(
                                f"[vision] {self.tracker_label} frame {i}: "
                                f"{len(boxes)} box(es), {ms:.0f} ms"
                            )
                    else:
                        print(f"[vision] {self.tracker_label} frame {i}: 丢失，复用上一框")
                        tracked = False
                        if skip_vlm and not boxes:
                            # tracker 彻底丢失且跳过 VLM → 退回 VLM
                            print("[vision] tracker 丢失，退回 VLM")
                            skip_vlm = False
                except Exception as exc:
                    print(f"[warn] tracker update 失败: {exc}")
                    tracked = False
                    if skip_vlm and not boxes:
                        skip_vlm = False

            self.last_boxes = list(boxes) if boxes else []
            if not boxes:
                # 本帧无框 → 重置所有稳定性计数
                stable_tracker.clear()
                print(f"[vision] frame {i}: no box")
                continue

            # ── 稳定性追踪 ──
            if tracked and self.tracker is not None:
                # tracker 保持列表顺序 → identity = 列表索引
                new_stable: dict[int, dict] = {}
                for j, box in enumerate(boxes):
                    if j in stable_tracker:
                        new_stable[j] = {
                            "count": stable_tracker[j]["count"] + 1,
                            "box": box,
                        }
                    else:
                        new_stable[j] = {"count": 1, "box": box}
                stable_tracker = new_stable
            else:
                # 无 tracker → IoU 匹配
                stable_tracker = _match_boxes_stable(
                    boxes,
                    stable_tracker,
                )

            # 收集稳定目标（连续出现 ≥ stable_frames）
            stable_ids = {iid for iid, info in stable_tracker.items() if info["count"] >= stable_frames}
            n_stable = len(stable_ids)
            if n_stable > 0:
                print(
                    f"[vision] frame {i}: {len(boxes)} box(es)  "
                    f"stable={n_stable}/{len(stable_tracker)} "
                    f"(need ≥{stable_frames} frames)"
                )

            # 计算深度 XYZ（仅对稳定目标）
            found: list[dict] = []
            for j, box in enumerate(boxes):
                # tracker 活跃时 identity=j；否则需确认是否在 stable_ids 中
                is_stable = False
                if tracked and self.tracker is not None:
                    is_stable = j in stable_ids
                else:
                    # 找到此 box 对应的 stable identity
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
                item = {"cam_xyz": xyz, "area": area, "box": dict(box)}
                found.append(item)
                if is_stable:
                    last_stable.append(item)

            if found:
                print(f"[vision] frame {i}: {len(found)} target(s) with depth  "
                       f"({sum(1 for _ in stable_ids)} stable)")
                for j, it in enumerate(found):
                    x, y, z = it["cam_xyz"]
                    print(f"  [{j}] cam=({x:.3f},{y:.3f},{z:.3f}) area={it['area']:.0f}")

        # 去重：last_stable 可能同一目标在多帧中重复出现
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
        if hasattr(self.worker, "close"):
            self.worker.close()


class GraspLiveOverlay:
    """真机/loop 时显示与 --preview 同风格的识别叠加窗。"""

    def __init__(self, title: str = "Locate grasp live", display_width: int = 960):
        from run.detect.vlm_2d import TkLiveViewer, load_cjk_font, tkinter_available

        if not tkinter_available():
            raise RuntimeError("无 DISPLAY，无法开视觉窗口（可用 --no-show-vision）")
        self._font = load_cjk_font(16)
        self._viewer = TkLiveViewer(title, lambda: None, display_width)
        print(
            "[vision-ui] 已开窗口（绿框/黄OBB/青长边/品红短边）；"
            "关窗或按 q 会请求退出循环"
        )

    def should_quit(self) -> bool:
        return self._viewer.should_quit()

    def pump(self) -> None:
        self._viewer.pump_events()

    def show_scan(
        self,
        *,
        frame_rgb,
        items: list[dict],
        depth_mm,
        fx: float,
        fy: float,
        cx: float,
        cy: float,
        R,
        t,
        offset: list[float],
        use_box_yaw: bool,
        status: str = "",
        query: str = "",
        aruco_cfg: dict | None = None,
        roi: dict | None = None,
    ) -> None:
        from PIL import ImageDraw

        from lib.vision.box_yaw import (
            draw_box_yaw_overlay,
            estimate_box_long_edge_yaw,
            fuse_aruco_into_box_yaw,
        )
        from run.detect.vlm_2d import box_center
        from lib.camera.depth import bbox_to_xyz_camera
        from lib.vision.aruco_yaw import draw_aruco_yaw_overlay
        from lib.vision_roi import draw_roi_overlay

        img = frame_rgb.copy()
        draw = ImageDraw.Draw(img)
        fw, fh = img.size
        roi_on = " ROI" if (roi and roi.get("enabled")) else ""
        draw.text(
            (10, 8),
            f"LIVE grasp | orange=ROI | yellow=OBB  cyan=LONG  magenta=SHORT | green=ArUco | q=quit{roi_on}",
            fill=(255, 220, 0),
            font=self._font,
        )
        draw.text(
            (10, 28),
            f"query={query!r}  {status}",
            fill=(200, 200, 200),
            font=self._font,
        )
        draw_roi_overlay(draw, roi, font=self._font, frame_size=(fw, fh))

        # 优先画有深度的 items；否则只画框
        boxes = [it["box"] for it in items if it.get("box")]
        if not boxes and hasattr(self, "_fallback_boxes"):
            boxes = self._fallback_boxes

        for it in items:
            box = it.get("box")
            if not box:
                continue
            x1, y1 = int(box["x1"]), int(box["y1"])
            x2, y2 = int(box["x2"]), int(box["y2"])
            draw.rectangle((x1, y1, x2, y2), outline=(0, 255, 0), width=3)
            xyz = it.get("cam_xyz")
            if xyz is None and depth_mm is not None:
                xyz = bbox_to_xyz_camera(
                    box,
                    depth_mm,
                    fx,
                    fy,
                    cx,
                    cy,
                    depth_min=0.1,
                    depth_max=5.0,
                    roi_shrink=0.4,
                    depth_percentile=10.0,
                )
            h = img.height
            cy_px = min(h - 4, y2 + 4)
            if xyz is None:
                draw.text((x1, cy_px), "cam XYZ: n/a", fill=(255, 140, 0), font=self._font)
            else:
                line = f"cam ({xyz[0]:.3f},{xyz[1]:.3f},{xyz[2]:.3f})"
                if R is not None and t is not None:
                    base = cam_to_base(np.array(xyz), R, t) + np.array(
                        offset, dtype=np.float64
                    )
                    line += f"  base ({base[0]:.3f},{base[1]:.3f},{base[2]:.3f})"
                if it.get("yaw_deg") is not None:
                    yd = it.get("yaw_deg_scaled", it["yaw_deg"])
                    line += f"  yaw={yd:.1f}°"
                    if it.get("yaw_deg_scaled") is not None and it["yaw_deg_scaled"] != it["yaw_deg"]:
                        line += f"(raw={it['yaw_deg']:.1f}°)"
                draw.text((x1, cy_px), line, fill=(0, 255, 255), font=self._font)
                cpx, cpy = box_center(box)
                r = 5
                draw.ellipse((cpx - r, cpy - r, cpx + r, cpy + r), fill=(255, 255, 0))

            if use_box_yaw and depth_mm is not None:
                import numpy as _np

                frame_bgr = None
                try:
                    frame_bgr = _np.asarray(frame_rgb)[:, :, ::-1].copy()
                except Exception:
                    frame_bgr = None
                depth_est = estimate_box_long_edge_yaw(
                    box,
                    depth_mm,
                    fx,
                    fy,
                    cx,
                    cy,
                    R_cam_to_base=R,
                    t_cam_to_base=t,
                )
                yaw_est, aruco_est = fuse_aruco_into_box_yaw(
                    depth_est,
                    frame_bgr,
                    box,
                    fx=fx,
                    fy=fy,
                    cx=cx,
                    cy=cy,
                    R_cam_to_base=R,
                    t_cam_to_base=t,
                    aruco_cfg=aruco_cfg,
                )
                if yaw_est is not None:
                    draw_box_yaw_overlay(
                        draw,
                        yaw_est,
                        box,
                        fx=fx,
                        fy=fy,
                        cx=cx,
                        cy=cy,
                        R=R,
                        t=t,
                        font=self._font,
                    )
                if aruco_est is not None:
                    draw_aruco_yaw_overlay(draw, aruco_est, font=self._font)

        self._viewer.show(img)
        self._viewer.pump_events()

    def close(self) -> None:
        try:
            self._viewer.close()
        except Exception:
            pass


def detect_objects_cam_xyz(
    *,
    text: str,
    mode: str,
    backend: str,
    model_path: str,
    server_url: str,
    api_key: str,
    vlm_timeout: float,
    infer_scale: float,
    serial: str,
    settle_frames: int,
    stable_frames: int = 8,
    tracker_cfg: dict | None = None,
) -> list[dict]:
    sess = LocateVisionSession(
        text=text,
        mode=mode,
        backend=backend,
        model_path=model_path,
        server_url=server_url,
        api_key=api_key,
        vlm_timeout=vlm_timeout,
        infer_scale=infer_scale,
        serial=serial,
        tracker_cfg=tracker_cfg,
    )
    try:
        return sess.detect_all(settle_frames, stable_frames=stable_frames)
    finally:
        sess.close()


def detect_object_cam_xyz(
    *,
    text: str,
    mode: str,
    backend: str,
    model_path: str,
    server_url: str,
    api_key: str,
    vlm_timeout: float,
    infer_scale: float,
    serial: str,
    settle_frames: int,
) -> tuple[float, float, float]:
    """兼容 once：多目标里取面积最大的一个。"""
    items = detect_objects_cam_xyz(
        text=text,
        mode=mode,
        backend=backend,
        model_path=model_path,
        server_url=server_url,
        api_key=api_key,
        vlm_timeout=vlm_timeout,
        infer_scale=infer_scale,
        serial=serial,
        settle_frames=settle_frames,
    )
    if not items:
        raise RuntimeError("未检测到有效目标 XYZ（检查 TEXT / 深度 / Kinect）")
    best = max(items, key=lambda d: d["area"])
    return tuple(best["cam_xyz"])  # type: ignore[return-value]


def _items_with_box_yaw(
    items: list[dict],
    *,
    depth_mm: object,
    fx: float,
    fy: float,
    cx: float,
    cy: float,
    R: np.ndarray,
    t: np.ndarray,
    grasp_q_base: list[float],
    min_aspect: float = 1.15,
    frame_bgr=None,
    aruco_cfg: dict | None = None,
    yaw_positive_scale: float = 1.0,
) -> list[dict]:
    """估计 yaw；失败或长宽比不合理的目标剔除。有 ArUco 时优先用码朝向。"""
    from lib.grasp.approach import grasp_quat_for_approach_dir
    from lib.vision.box_yaw import estimate_box_long_edge_yaw, fuse_aruco_into_box_yaw

    out: list[dict] = []
    for i, it in enumerate(items):
        box = it.get("box")
        if not box:
            print(f"[skip] 目标{i} 无检测框，无法估 yaw")
            continue
        depth_est = estimate_box_long_edge_yaw(
            box,
            depth_mm,
            fx,
            fy,
            cx,
            cy,
            R_cam_to_base=R,
            t_cam_to_base=t,
        )
        est, aruco = fuse_aruco_into_box_yaw(
            depth_est,
            frame_bgr,
            box,
            fx=fx,
            fy=fy,
            cx=cx,
            cy=cy,
            R_cam_to_base=R,
            t_cam_to_base=t,
            aruco_cfg=aruco_cfg,
        )
        if est is None:
            print(f"[skip] 目标{i} yaw 估计失败（深度/顶面点不足，且无 ArUco）")
            continue
        if aruco is not None:
            print(
                f"[yaw] ArUco id={aruco.marker_id} → long={np.degrees(aruco.yaw_rad):.1f}° "
                f"[{aruco.yaw_source}] 覆盖朝向"
            )
        elif (
            est.width_m > 1e-6
            and est.length_m / est.width_m < min_aspect
            and not str(est.method).startswith("aruco")
        ):
            print(
                f"[skip] 目标{i} L/W={est.length_m:.3f}/{est.width_m:.3f} "
                f"不像扁盒子，跳过 yaw 抓取"
            )
            continue
        gq = grasp_quat_for_approach_dir(
            grasp_q_base, est.long_axis_xy.tolist(),
            positive_scale=yaw_positive_scale,
        )
        yaw_deg = float(np.degrees(est.yaw_rad))
        yaw_deg_scaled = yaw_deg
        if yaw_positive_scale != 1.0 and est.yaw_rad > 0:
            yaw_deg_scaled = yaw_deg * yaw_positive_scale
        print(
            f"[yaw] long={yaw_deg:.1f}°  L={est.length_m:.3f} W={est.width_m:.3f}  "
            f"n={est.n_points}  {est.method}  approach=long(抓短边)"
            + (f"  scaled={yaw_deg_scaled:.1f}° ({yaw_positive_scale:.2f}x)" if yaw_positive_scale != 1.0 and est.yaw_rad > 0 else "")
        )
        merged = dict(it)
        merged["grasp_quat"] = gq
        merged["approach_dir"] = est.long_axis_xy.tolist()
        merged["lateral_dir"] = est.short_axis_xy.tolist()
        merged["yaw_deg"] = yaw_deg
        merged["yaw_deg_scaled"] = yaw_deg_scaled
        merged["yaw_method"] = est.method
        merged["length_m"] = float(est.length_m)
        merged["width_m"] = float(est.width_m)
        out.append(merged)
    return out


def run_vision_preview(
    *,
    text: str,
    mode: str,
    backend: str,
    model_path: str,
    server_url: str,
    api_key: str,
    vlm_timeout: float,
    infer_scale: float,
    serial: str,
    handeye_path: Path | None,
    grasp_offset: list[float],
    display_width: int = 960,
    aruco_cfg: dict | None = None,
    tracker_cfg: dict | None = None,
    roi: dict | None = None,
) -> int:
    """仅预览：按 i 重新 Infer，按 q 退出；绝不发运动。"""
    import cv2
    from PIL import Image, ImageDraw

    from tool.detect.detect_by_text import sanitize_boxes
    from run.detect.vlm_2d import TkLiveViewer, box_center, load_cjk_font, tkinter_available
    from tool.detect.detect_video import infer_boxes
    from lib.vision.box_yaw import (
        draw_box_yaw_overlay,
        estimate_box_long_edge_yaw,
        fuse_aruco_into_box_yaw,
    )
    from lib.vision.aruco_yaw import draw_aruco_yaw_overlay
    from lib.camera.depth import bbox_to_xyz_camera, get_color_intrinsics
    from lib.camera.kinect import open_kinect
    from lib.vision_roi import draw_roi_overlay, filter_items_by_roi, normalize_roi

    if not tkinter_available():
        print("[error] 无显示环境（DISPLAY），无法 --preview", file=sys.stderr)
        return 1

    R = t = None
    if handeye_path is not None:
        R, t = load_handeye(handeye_path)
        print(f"[preview] handeye={handeye_path}")

    worker = _make_locate_worker(
        backend=backend,
        model_path=model_path,
        server_url=server_url,
        api_key=api_key,
        vlm_timeout=vlm_timeout,
    )
    print(f"[preview] Opening Kinect serial={serial} ...（不会控制机器人）")
    k4a = open_kinect(serial=serial, device_id=-1, fps=15, depth=True)
    fx, fy, cx, cy = get_color_intrinsics(k4a)
    font = load_cjk_font(16)
    force = {"flag": True}
    boxes: list = []
    roi_n = normalize_roi(roi)

    def _force() -> None:
        force["flag"] = True
        print("[preview] force infer")

    viewer = TkLiveViewer("LocateAnything grasp preview (q=quit i=infer)", _force, display_width)
    tracker = _create_grasp_tracker(tracker_cfg)
    track_tag = getattr(tracker, "label", "none") if tracker else "none"
    print(
        f"[preview] 绿框=检测；橙框=ROI；黄框=顶面旋转外接；青线=长边；品红=短边；绿码=ArUco；"
        f"tracker={track_tag}；roi={'on' if roi_n else 'off'}；"
        f"有 ArUco 时优先用码朝向；i=重识别，q=退出。不控臂。"
    )

    try:
        while not viewer.should_quit():
            cap = k4a.get_capture(timeout=1000)
            if cap is None or cap.color is None:
                viewer.pump_events()
                continue
            frame_bgr = cv2.cvtColor(cap.color, cv2.COLOR_BGRA2BGR)
            frame_rgb = Image.fromarray(cv2.cvtColor(frame_bgr, cv2.COLOR_BGR2RGB))
            h, w = frame_bgr.shape[:2]

            just_infer = False
            if force["flag"]:
                force["flag"] = False
                just_infer = True
                t0 = time.time()
                _, boxes, _, _ = infer_boxes(
                    worker, frame_rgb, text, mode, False, infer_scale
                )
                boxes = sanitize_boxes(boxes, w, h)
                if roi_n is not None:
                    as_items = [{"box": b} for b in boxes]
                    kept, dropped = filter_items_by_roi(as_items, roi, frame_w=w, frame_h=h)
                    if dropped:
                        print(f"[preview] ROI 过滤掉 {dropped} 个")
                    boxes = [it["box"] for it in kept]
                print(f"[preview] infer {len(boxes)} box(es) in {(time.time()-t0)*1000:.0f} ms")
                if tracker is not None and boxes:
                    try:
                        tracker.reset(frame_bgr, boxes)
                    except Exception as exc:
                        print(f"[warn] tracker reset 失败: {exc}")
            elif tracker is not None:
                try:
                    upd = tracker.update(frame_bgr)
                    if upd:
                        boxes = sanitize_boxes(upd, w, h)
                        if roi_n is not None:
                            as_items = [{"box": b} for b in boxes]
                            kept, _ = filter_items_by_roi(as_items, roi, frame_w=w, frame_h=h)
                            boxes = [it["box"] for it in kept]
                    elif boxes:
                        # tracker 丢了一帧但还有旧框，继续用旧框
                        print(f"[preview] {track_tag} 本帧丢失，复用上一框")
                    else:
                        # tracker 彻底丢失 → 自动 VLM
                        print("[preview] tracker 丢失，自动重新 VLM 识别")
                        force["flag"] = True
                        continue
                except Exception as exc:
                    print(f"[warn] tracker update 失败: {exc}")
                    if not boxes:
                        force["flag"] = True
                        continue

            draw = ImageDraw.Draw(frame_rgb)
            draw.text(
                (10, 8),
                f"PREVIEW | tracker={track_tag} | orange=ROI yellow=OBB cyan=LONG | q/i",
                fill=(255, 220, 0),
                font=font,
            )
            draw.text((10, 28), f"query={text!r} mode={mode}", fill=(200, 200, 200), font=font)
            draw_roi_overlay(draw, roi, font=font, frame_size=(w, h))

            for box in boxes:
                x1, y1, x2, y2 = int(box["x1"]), int(box["y1"]), int(box["x2"]), int(box["y2"])
                draw.rectangle((x1, y1, x2, y2), outline=(0, 255, 0), width=3)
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
                        base = cam_to_base(np.array(xyz), R, t) + np.array(
                            grasp_offset, dtype=np.float64
                        )
                        line += f"  base ({base[0]:.3f},{base[1]:.3f},{base[2]:.3f})"
                    draw.text((x1, cy_px), line, fill=(0, 255, 255), font=font)
                    cpx, cpy = box_center(box)
                    r = 5
                    draw.ellipse((cpx - r, cpy - r, cpx + r, cpy + r), fill=(255, 255, 0))

                yaw_depth = estimate_box_long_edge_yaw(
                    box,
                    cap.transformed_depth,
                    fx,
                    fy,
                    cx,
                    cy,
                    R_cam_to_base=R,
                    t_cam_to_base=t,
                )
                aruco_cfg_local = aruco_cfg
                yaw_est, aruco_est = fuse_aruco_into_box_yaw(
                    yaw_depth,
                    frame_bgr,
                    box,
                    fx=fx,
                    fy=fy,
                    cx=cx,
                    cy=cy,
                    R_cam_to_base=R,
                    t_cam_to_base=t,
                    aruco_cfg=aruco_cfg_local,
                )
                if yaw_est is not None:
                    draw_box_yaw_overlay(
                        draw,
                        yaw_est,
                        box,
                        fx=fx,
                        fy=fy,
                        cx=cx,
                        cy=cy,
                        R=R,
                        t=t,
                        font=font,
                    )
                    if just_infer:
                        print(
                            f"[yaw] long={np.degrees(yaw_est.yaw_rad):.1f}°  "
                            f"L={yaw_est.length_m:.3f} W={yaw_est.width_m:.3f}  "
                            f"n={yaw_est.n_points}  {yaw_est.method}"
                        )
                else:
                    draw.text(
                        (x1, max(4, y1 - 18)),
                        "yaw: n/a (depth)",
                        fill=(255, 140, 0),
                        font=font,
                    )
                if aruco_est is not None:
                    draw_aruco_yaw_overlay(draw, aruco_est, font=font)
                    if just_infer:
                        print(
                            f"[yaw] ArUco id={aruco_est.marker_id} "
                            f"long={np.degrees(aruco_est.yaw_rad):.1f}° "
                            f"[{aruco_est.yaw_source}]"
                        )

            viewer.show(frame_rgb)
            viewer.pump_events()
    finally:
        k4a.stop()
        viewer.close()
        if hasattr(worker, "close"):
            worker.close()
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
        defaults = flat_defaults(cfg, "locate")
    except Exception as exc:
        print(f"[warn] 读取参数文件失败 ({exc})，使用内置默认", file=sys.stderr)
        defaults = {}

    p = argparse.ArgumentParser(
        description="LocateAnything→手眼→MoveP（默认 dry-run；参数见 --params）",
        parents=[pre],
    )
    p.set_defaults(**defaults)
    p.add_argument("--ip", default=defaults.get("ip", "10.192.1.2"))
    p.add_argument("--port", type=int, default=int(defaults.get("port", 5000)))
    p.add_argument("--accid", default=defaults.get("accid", "DACH_TRON2A_130"))
    p.add_argument("--timeout", type=float, default=float(defaults.get("timeout", 15.0)))
    p.add_argument("--home-json", type=Path, default=defaults.get("home_json", DEFAULT_HOME_JSON))
    p.add_argument("--handeye-json", type=Path, default=defaults.get("handeye_json"))
    p.add_argument("--text", default=defaults.get("text", "mouse"))
    p.add_argument(
        "--mode",
        choices=("phrase", "single", "category"),
        default=defaults.get("mode", "phrase"),
    )
    p.add_argument("--model", default=defaults.get("model", DEFAULT_MODEL))
    p.add_argument(
        "--vlm-backend",
        choices=("local", "remote"),
        default=defaults.get("vlm_backend", "local"),
    )
    p.add_argument("--vlm-server", default=defaults.get("vlm_server", "http://127.0.0.1:8765"))
    p.add_argument("--vlm-api-key", default=defaults.get("vlm_api_key", ""))
    p.add_argument("--vlm-timeout", type=float, default=float(defaults.get("vlm_timeout", 120.0)))
    p.add_argument("--infer-scale", type=float, default=float(defaults.get("infer_scale", 0.6)))
    p.add_argument("--kinect-serial", default=defaults.get("kinect_serial", "000008613612"))
    p.add_argument("--settle-frames", type=int, default=int(defaults.get("settle_frames", 12)))
    p.add_argument(
        "--stable-frames",
        type=int,
        default=int(defaults.get("stable_frames", 8)),
        help="目标需连续出现此帧数才视为稳定、允许抓取；≤settle_frames",
    )
    p.add_argument(
        "--tracker",
        choices=("none", "ostrack", "csrt"),
        default=str(defaults.get("tracker_kind", "none")),
        help="VLM 后中间帧跟框：none | ostrack | csrt（默认读 JSON）",
    )
    p.add_argument("--time-movej-to-home", type=float, default=float(defaults.get("time_movej_to_home", 5.0)))
    p.add_argument("--time-movep-y-align", type=float, default=float(defaults.get("time_movep_y_align", 5.0)))
    p.add_argument(
        "--time-movep-rotate-yaw",
        type=float,
        default=float(defaults.get("time_movep_rotate_yaw", 2.5)),
        help="原地转爪 MoveP 时长(秒)",
    )
    p.add_argument("--time-movep-grasp", type=float, default=float(defaults.get("time_movep_grasp", 5.0)))
    p.add_argument(
        "--movep-quat-eps-deg",
        type=float,
        default=float(defaults.get("movep_quat_eps_deg", 12.0)),
        help="rotate yaw 后姿态角误差上限(度)",
    )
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
    p.add_argument(
        "--use-box-yaw",
        action=argparse.BooleanOptionalAction,
        default=bool(defaults.get("use_box_yaw", False)),
        help="估计盒子长边 yaw：转 quat + 沿短边逼近；默认关闭=固定 quat + 原 Y/X",
    )
    p.add_argument(
        "--use-close-box-yaw",
        action=argparse.BooleanOptionalAction,
        default=bool(defaults.get("use_close_box_yaw", False)),
        help="close_box_yaw 逼近：约束矩形+沿长边逼近（box_yaw 优化版，隐含 yaw 估计）",
    )
    p.add_argument(
        "--approach-limit-m",
        type=float,
        default=float(defaults.get("approach_limit_m", 0.05)),
        help="close_box_yaw 逼近停止距离(米)，从物体中心沿长边偏移=width/2+limit",
    )
    p.add_argument(
        "--close-rect-multiplier",
        type=float,
        default=float(defaults.get("close_rect_multiplier", 2.0)),
        help="close_box_yaw 约束矩形边长倍率",
    )
    p.add_argument(
        "--aruco-yaw",
        action=argparse.BooleanOptionalAction,
        default=None,
        help="用物体表面 ArUco 优化朝向（覆盖 JSON aruco_yaw.enabled；需 --use-box-yaw）",
    )
    p.add_argument(
        "--aruco-marker-id",
        type=int,
        default=None,
        help="ArUco id（默认读 JSON，当前 0）",
    )
    p.add_argument(
        "--aruco-size-m",
        type=float,
        default=None,
        help="ArUco 黑框边长米（默认 0.025）",
    )
    p.add_argument(
        "--aruco-long-axis",
        choices=("x", "y"),
        default=None,
        help="码的哪根轴对齐盒子长边（默认 x）",
    )
    p.add_argument(
        "--aruco-yaw-offset-deg",
        type=float,
        default=None,
        help="ArUco 朝向固定偏角(度)",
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
        "--show-vision",
        action=argparse.BooleanOptionalAction,
        default=bool(defaults.get("show_vision", True)),
        help="真机/loop 时显示识别叠加窗（默认开；--no-show-vision 关闭）",
    )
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
        args.time_movep_rotate_yaw = t
    # ArUco 朝向：JSON 默认 + CLI 覆盖
    aruco = dict(defaults.get("aruco_yaw") or {})
    if args.aruco_yaw is not None:
        aruco["enabled"] = bool(args.aruco_yaw)
    if args.aruco_marker_id is not None:
        aruco["marker_id"] = int(args.aruco_marker_id)
    if args.aruco_size_m is not None:
        aruco["marker_size_m"] = float(args.aruco_size_m)
    if args.aruco_long_axis is not None:
        aruco["long_axis"] = str(args.aruco_long_axis)
    if args.aruco_yaw_offset_deg is not None:
        aruco["yaw_offset_deg"] = float(args.aruco_yaw_offset_deg)
    args.aruco_yaw = aruco
    # tracker：JSON + CLI --tracker
    tr = dict(defaults.get("tracker") or {})
    tr["kind"] = str(args.tracker)
    args.tracker = tr
    print(f"[vision] tracker={tr.get('kind', 'none')}")
    # ROI：归一化并打印状态
    from lib.vision_roi import normalize_roi

    if normalize_roi(args.vision_roi):
        r = args.vision_roi
        print(
            f"[vision] ROI on  "
            f"({r.get('x1')},{r.get('y1')})-({r.get('x2')},{r.get('y2')})  "
            f"ref={r.get('image_width')}x{r.get('image_height')}"
        )
    else:
        print("[vision] ROI off（全图）")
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
            text=args.text,
            mode=args.mode,
            backend=args.vlm_backend,
            model_path=args.model,
            server_url=args.vlm_server,
            api_key=args.vlm_api_key,
            vlm_timeout=args.vlm_timeout,
            infer_scale=args.infer_scale,
            serial=args.kinect_serial,
            handeye_path=handeye_path,
            grasp_offset=offset,
            aruco_cfg=getattr(args, "aruco_yaw", None),
            tracker_cfg=getattr(args, "tracker", None),
            roi=getattr(args, "vision_roi", None),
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
        parts = [p.strip() for p in raw.replace("|", ";").split(";") if p.strip()]
        out: list[list[float]] = []
        for p in parts:
            nums = [float(x) for x in p.split(",")]
            if len(nums) != 3:
                raise ValueError(f"mock 目标需要 3 个数: {p}")
            out.append(nums)
        return out

    R = t = None
    vision_sess: LocateVisionSession | None = None
    live_ui: GraspLiveOverlay | None = None
    mock_queue: list[list[float]] | None = None

    if args.mock_xyz_base:
        try:
            mock_queue = parse_mock_bases(args.mock_xyz_base)
        except ValueError as exc:
            print(f"[error] {exc}", file=sys.stderr)
            return 1
        print(f"[vision] mock {len(mock_queue)} base target(s)")
        if args.show_vision:
            print("[warn] mock 模式无相机画面，--show-vision 无效")
    else:
        handeye_path = args.handeye_json or _latest_handeye(DEFAULT_HANDEYE_GLOB)
        print(f"[handeye] {handeye_path}")
        R, t = load_handeye(handeye_path)
        # 常驻视觉会话：loop / yaw / 显示窗口 任一需要
        if args.loop or args.use_box_yaw or args.use_close_box_yaw or args.show_vision:
            vision_sess = LocateVisionSession(
                text=args.text,
                mode=args.mode,
                backend=args.vlm_backend,
                model_path=args.model,
                server_url=args.vlm_server,
                api_key=args.vlm_api_key,
                vlm_timeout=args.vlm_timeout,
                infer_scale=args.infer_scale,
                serial=args.kinect_serial,
                tracker_cfg=getattr(args, "tracker", None),
            )
        if args.show_vision:
            try:
                live_ui = GraspLiveOverlay(
                    title="Locate grasp LIVE (q=quit loop)",
                    display_width=960,
                )
            except RuntimeError as exc:
                print(f"[warn] {exc}；继续无窗口运行")
                live_ui = None

    def _refresh_vision_ui(items: list[dict], status: str = "") -> bool:
        """刷新叠加窗；若用户按 q/关窗返回 False。"""
        if live_ui is None or vision_sess is None:
            return True
        if vision_sess.last_frame_rgb is None:
            live_ui.pump()
            return not live_ui.should_quit()
        live_ui.show_scan(
            frame_rgb=vision_sess.last_frame_rgb,
            items=items,
            depth_mm=vision_sess.last_depth,
            fx=vision_sess.fx,
            fy=vision_sess.fy,
            cx=vision_sess.cx,
            cy=vision_sess.cy,
            R=R,
            t=t,
            offset=offset,
            use_box_yaw=bool(args.use_box_yaw or args.use_close_box_yaw),
            status=status,
            query=str(args.text),
            aruco_cfg=getattr(args, "aruco_yaw", None),
            roi=getattr(args, "vision_roi", None),
        )
        return not live_ui.should_quit()

    def scan_planned(*, reuse_tracker: bool = False):
        if mock_queue is not None:
            bases = list(mock_queue)
            cams = [None] * len(bases)
            areas = [1.0] * len(bases)
            grasp_quats = [None] * len(bases)
            approach_dirs = [None] * len(bases)
            lateral_dirs = [None] * len(bases)
            yaw_degs = [None] * len(bases)
            lengths = [0.0] * len(bases)
            widths = [0.0] * len(bases)
            if args.use_box_yaw or args.use_close_box_yaw:
                print("[warn] mock 模式无法估 yaw，请关 --use-box-yaw/--use-close-box-yaw 或走真视觉")
            if not args.loop:
                bases = bases[:1]
                cams, areas = cams[:1], areas[:1]
                grasp_quats = grasp_quats[:1]
                approach_dirs = approach_dirs[:1]
                lateral_dirs = lateral_dirs[:1]
                yaw_degs = yaw_degs[:1]
                lengths = lengths[:1]
                widths = widths[:1]
            items_ui: list[dict] = []
        else:
            if vision_sess is not None:
                items = vision_sess.detect_all(args.settle_frames, reuse_tracker=reuse_tracker, stable_frames=args.stable_frames)
            else:
                items = detect_objects_cam_xyz(
                    text=args.text,
                    mode=args.mode,
                    backend=args.vlm_backend,
                    model_path=args.model,
                    server_url=args.vlm_server,
                    api_key=args.vlm_api_key,
                    vlm_timeout=args.vlm_timeout,
                    infer_scale=args.infer_scale,
                    serial=args.kinect_serial,
                    settle_frames=args.settle_frames,
                    stable_frames=args.stable_frames,
                    tracker_cfg=getattr(args, "tracker", None),
                )
            if not items:
                _refresh_vision_ui([], status="no target")
                return []
            # ROI 区域过滤
            from lib.vision_roi import filter_items_by_roi

            fw = fh = None
            if vision_sess is not None and vision_sess.last_frame_bgr is not None:
                fh, fw = vision_sess.last_frame_bgr.shape[:2]
            kept, dropped = filter_items_by_roi(
                items,
                getattr(args, "vision_roi", None),
                frame_w=fw,
                frame_h=fh,
            )
            if dropped:
                print(f"[roi] 过滤掉 {dropped} 个 ROI 外目标，保留 {len(kept)}")
            items = kept
            if not items:
                _refresh_vision_ui([], status="no target (ROI)")
                return []
            if args.use_box_yaw or args.use_close_box_yaw:
                if vision_sess is None or vision_sess.last_depth is None:
                    print("[error] use_box_yaw 需要 Kinect 深度帧", file=sys.stderr)
                    return []
                items = _items_with_box_yaw(
                    items,
                    depth_mm=vision_sess.last_depth,
                    fx=vision_sess.fx,
                    fy=vision_sess.fy,
                    cx=vision_sess.cx,
                    cy=vision_sess.cy,
                    R=R,
                    t=t,
                    grasp_q_base=grasp_q,
                    frame_bgr=vision_sess.last_frame_bgr,
                    aruco_cfg=getattr(args, "aruco_yaw", None),
                    yaw_positive_scale=float(getattr(args, "yaw_positive_scale", 1.0)),
                )
                if not items:
                    _refresh_vision_ui([], status="yaw fail / skipped")
                    return []
            items_ui = list(items)
            if not args.loop:
                items = [max(items, key=lambda d: d["area"])]
                items_ui = list(items)
            bases = []
            cams = []
            areas = []
            grasp_quats = []
            approach_dirs = []
            lateral_dirs = []
            yaw_degs = []
            lengths = []
            widths = []
            assert R is not None and t is not None
            for it in items:
                cam = it["cam_xyz"]
                base = cam_to_base(np.array(cam), R, t)
                bases.append(base.tolist())
                cams.append(cam)
                areas.append(float(it["area"]))
                grasp_quats.append(it.get("grasp_quat"))
                approach_dirs.append(it.get("approach_dir"))
                lateral_dirs.append(it.get("lateral_dir"))
                yaw_degs.append(it.get("yaw_deg"))
                lengths.append(float(it.get("length_m", 0.0)))
                widths.append(float(it.get("width_m", 0.0)))
                print(
                    f"[handeye] cam {tuple(round(float(x), 4) for x in cam)} → "
                    f"base {tuple(round(float(x), 4) for x in base)}"
                )
        skip_by_idx: dict[int, str] = {}
        planned = plan_and_rank_targets(
            bases,
            offset=offset,
            right_z_min=args.right_z_min,
            check_xyz=_check_xyz,
            ws_right=WS_RIGHT,
            sort_by=str(args.sort_by),
            cam_xyz_list=cams,
            areas=areas,
            grasp_quats=grasp_quats,
            approach_dirs=approach_dirs,
            lateral_dirs=lateral_dirs,
            yaw_degs=yaw_degs,
            lengths=lengths,
            widths=widths,
            skip_reasons_by_index=skip_by_idx,
        )
        # 识别排序后预检：超实用极限 / |yaw|过大 → 不伸臂
        from lib.grasp.grasp_reach import filter_reachable_targets
        planned = filter_reachable_targets(planned, args=args, items=items_ui)
        for i, pt in enumerate(planned):
            extra = ""
            if pt.yaw_deg is not None:
                extra = f"  yaw={pt.yaw_deg:.1f}°"
            if pt.length_m > 1e-6:
                extra += f"  L={pt.length_m:.3f} W={pt.width_m:.3f}"
            print(f"[rank] #{i} dist={pt.dist_xy:.3f} xyz={pt.xyz}{extra}")
        if not _refresh_vision_ui(
            items_ui if mock_queue is None else [],
            status=f"n={len(planned)} planned",
        ):
            raise KeyboardInterrupt
        return planned

    url = f"ws://{args.ip}:{args.port}"
    ws = None

    if do_send:
        print(f"[info] connect {url}")
        ws = websocket.create_connection(url, timeout=args.timeout)

    try:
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
                f"idle={args.idle_sec}s  max_grasps={args.max_grasps}  "
                f"use_box_yaw={args.use_box_yaw}  close_box_yaw={args.use_close_box_yaw}  show_vision={args.show_vision}"
            )
        elif args.use_close_box_yaw:
            print(f"[info] close_box_yaw=on：约束矩形+沿长边逼近  limit={args.approach_limit_m}m  mult={args.close_rect_multiplier}")
        elif args.use_box_yaw:
            print("[info] use_box_yaw=on：每目标估 yaw，沿长边逼近抓短边")
        if live_ui is not None:
            print("[info] 识别叠加窗已开（与 preview 同风格）；关窗或按 q 结束循环")

        grasp_n = 0
        first_scan = True
        while True:
            try:
                reuse = not first_scan and args.loop and vision_sess is not None and vision_sess.tracker is not None
                planned = scan_planned(reuse_tracker=reuse)
                first_scan = False
            except RuntimeError as exc:
                print(f"[vision] {exc}")
                planned = []

            if not planned:
                if not args.loop or args.exit_when_empty:
                    print("[done] 无可用目标，结束" + ("（dry-run）" if not do_send else ""))
                    return 0 if grasp_n else 3
                print(f"[loop] 无目标，{args.idle_sec}s 后重试 …")
                # 空闲后强制刷新 VLM，避免 tracker 复用旧框
                if vision_sess is not None and vision_sess.tracker is not None:
                    vision_sess.tracker._sessions = []
                    vision_sess.last_boxes = []
                first_scan = True
                idle_t = max(0.1, float(args.idle_sec))
                t_end = time.time() + idle_t
                while time.time() < t_end:
                    if live_ui is not None:
                        live_ui.pump()
                        if live_ui.should_quit():
                            print("\n[done] 视觉窗口关闭，退出循环")
                            return 0
                    time.sleep(0.05)
                continue

            # loop 模式：每次只抓最近的一个目标，抓完强制重新识别
            batch = planned[:1]
            if not args.loop:
                batch = planned[:1]

            any_ok = False
            for pt in batch:
                # 每次抓取前强制刷新视觉：避免 tracker 复用旧场景的框
                if vision_sess is not None and vision_sess.tracker is not None:
                    vision_sess.tracker._sessions = []
                    vision_sess.last_boxes = []
                first_scan = True

                q_grasp = pt.grasp_quat if pt.grasp_quat is not None else grasp_q
                yaw_note = f"  yaw={pt.yaw_deg:.1f}°" if pt.yaw_deg is not None else ""
                quat_note = (
                    f"align={grasp_q}  grasp={q_grasp}"
                    if pt.grasp_quat is not None
                    else f"quat={q_grasp}"
                )
                print(
                    f"\n[grasp] #{grasp_n + 1} xyz={pt.xyz} dist={pt.dist_xy:.3f} "
                    f"{quat_note}{yaw_note}"
                )
                print("[loop] 开始抓取动作 → 完成后将重新识别")
                skip_reason: list[str] = []
                rc = execute_one_grasp(
                    ws=ws,
                    args=args,
                    do_send=do_send,
                    target_xyz=pt.xyz,
                    grasp_q=grasp_q,
                    grasp_q_final=q_grasp if pt.grasp_quat is not None else None,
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
                    approach_dir=pt.approach_dir,
                    lateral_dir=pt.lateral_dir,
                    length_m=pt.length_m,
                    width_m=pt.width_m,
                    skip_reason_out=skip_reason,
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
                idle_t = max(0.1, float(args.idle_sec))
                t_end = time.time() + idle_t
                while time.time() < t_end:
                    if live_ui is not None:
                        live_ui.pump()
                        if live_ui.should_quit():
                            print("\n[done] 视觉窗口关闭，退出循环")
                            return 0
                    time.sleep(0.05)
    except KeyboardInterrupt:
        print("\n[done] Ctrl+C / 关窗，退出循环")
        return 0
    finally:
        if live_ui is not None:
            live_ui.close()
        if vision_sess is not None:
            vision_sess.close()
        if ws is not None:
            ws.close()


if __name__ == "__main__":
    raise SystemExit(main())
