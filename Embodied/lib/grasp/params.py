"""加载 grasp_params.json，供 yolo/locate 抓取脚本共用。"""

from __future__ import annotations

import json
import os
from pathlib import Path
from typing import Any

_EMB = Path(__file__).resolve().parents[2]
DEFAULT_PARAMS = Path(
    os.environ.get("GRASP_PARAMS", str(_EMB / "config" / "grasp_params.json"))
)


_PROJ = _EMB.parent.parent  # $HOME（eagle_models 等与 eagle/ 同级）

def _resolve_path(raw: str) -> Path:
    """相对路径 → 绝对（相对项目根 eagle/），绝对路径不变。"""
    p = Path(raw).expanduser()
    if not p.is_absolute():
        p = (_PROJ / p).resolve()
    return p


def load_grasp_params(path: Path | None = None) -> dict[str, Any]:
    p = Path(path) if path else DEFAULT_PARAMS
    p = p.expanduser()
    if not p.is_file():
        raise FileNotFoundError(f"参数文件不存在: {p}")
    data = json.loads(p.read_text(encoding="utf-8"))
    if not isinstance(data, dict):
        raise ValueError("grasp_params 须为 JSON object")
    return data


def resolve_home_json(cfg: dict[str, Any], pipeline: str) -> Path:
    hj = cfg.get("home_json") or {}
    if isinstance(hj, str):
        raw = hj
    else:
        raw = hj.get(pipeline) or hj.get("yolo")
    if not raw:
        raise ValueError(f"home_json.{pipeline} 未配置")
    path = Path(str(raw)).expanduser()
    if not path.is_absolute():
        path = _EMB / path
    return path


def flat_defaults(cfg: dict[str, Any], pipeline: str) -> dict[str, Any]:
    """映射为 argparse 可用的默认值（不含 store_true 类，那些在 apply_flags 处理）。"""
    robot = cfg.get("robot") or {}
    times = cfg.get("times") or {}
    claw = cfg.get("claw") or {}
    approach = cfg.get("approach") or {}
    vision = cfg.get("vision") or {}
    flags = cfg.get("flags") or {}

    offset = approach.get("grasp_offset_base_m") or [0, 0, 0]
    if not (isinstance(offset, (list, tuple)) and len(offset) == 3):
        offset = [0.0, 0.0, 0.0]
    offset = [float(offset[0]), float(offset[1]), float(offset[2])]
    # 专用高度补偿：叠到 base Z（+Z 向上，往下抓用负值）
    offset[2] += float(approach.get("grasp_z_offset_m", 0.0) or 0.0)
    offset_s = ",".join(str(x) for x in offset)

    out: dict[str, Any] = {
        "ip": str(robot.get("ip", "10.192.1.2")),
        "port": int(robot.get("port", 5000)),
        "accid": str(robot.get("accid", "DACH_TRON2A_130")),
        "timeout": float(robot.get("timeout", 15.0)),
        "home_json": resolve_home_json(cfg, pipeline),
        "kinect_serial": str(vision.get("kinect_serial", "000030413612")),
        "settle_frames": int(vision.get("settle_frames", 12)),
        "vision_roi": dict(vision.get("roi") or {}),
        "time_movej_to_home": float(times.get("movej_to_home", 5.0)),
        "time_movep_y_align": float(times.get("movep_y_align", 5.0)),
        "time_movep_grasp": float(times.get("movep_grasp", 5.0)),
        "time_movep_rotate_yaw": float(
            times.get(
                "movep_rotate_yaw",
                float(times.get("movep_y_align", 5.0)) * 1.4,
            )
        ),
        # 抓后先去 via（兼容旧键 movej_home_after_grasp）
        "time_movej_via_after_grasp": float(
            times.get(
                "movej_via_after_grasp",
                times.get("movej_home_after_grasp", 5.0),
            )
        ),
        "time_movej_to_drop": float(times.get("movej_to_drop", 5.0)),
        "time_movej_to_via": float(times.get("movej_to_via", 5.0)),
        "time_movej_home_after_drop": float(times.get("movej_home_after_drop", 5.0)),
        "open_pct": float(claw.get("open_pct", 80.0)),
        "close_pct": float(claw.get("close_pct", 0.0)),
        "claw_max_open_m": float(claw.get("max_open_m", 0.08)),
        "close_from_short_side": bool(claw.get("close_from_short_side", False)),
        "close_short_ratio": float(claw.get("close_short_ratio", 0.7)),
        "close_pct_min": float(claw.get("close_pct_min", 5.0)),
        "close_pct_max": float(claw.get("close_pct_max", 95.0)),
        "claw_speed": float(claw.get("speed", 50.0)),
        "claw_force": float(claw.get("force", 50.0)),
        "hold_after_grasp": float(claw.get("hold_after_grasp_sec", 1.0)),
        "y_first": bool(approach.get("y_first", True)),
        "approach_y_eps": float(approach.get("y_eps_m", 0.02)),
        "x_standoff_m": float(approach.get("x_standoff_m", 0.0)),
        "movep_reach_eps_m": float(approach.get("movep_reach_eps_m", 0.035)),
        "grasp_best_effort_remain_m": float(
            approach.get("grasp_best_effort_remain_m", 0.05)
        ),
        "movep_quat_eps_deg": float(approach.get("movep_quat_eps_deg", 12.0)),
        "use_box_yaw": bool(approach.get("use_box_yaw", False)),
        "use_close_box_yaw": bool(approach.get("use_close_box_yaw", False)),
        "yaw_max_grasp_deg": (
            None
            if approach.get("yaw_max_grasp_deg") is None
            or approach.get("yaw_max_grasp_deg") == ""
            else float(approach.get("yaw_max_grasp_deg"))
        ),
        "approach_limit_m": float(approach.get("approach_limit_m", 0.0)),
        "grasp_along_inset_ratio": float(approach.get("grasp_along_inset_ratio", 0.25)),
        "grasp_along_inset_m": (
            None
            if approach.get("grasp_along_inset_m") is None
            or approach.get("grasp_along_inset_m") == ""
            else float(approach.get("grasp_along_inset_m"))
        ),
        "close_rect_multiplier": float(approach.get("close_rect_multiplier", 2.0)),
        "yaw_positive_scale": float(approach.get("yaw_positive_scale", 1.0)),
        "grasp_offset_base": offset_s,
        "right_z_min": (
            None
            if approach.get("right_z_min_m") is None
            else float(approach.get("right_z_min_m"))
        ),
        "right_x_max_practical_m": (
            None
            if approach.get("right_x_max_practical_m") is None
            or approach.get("right_x_max_practical_m") == ""
            else float(approach.get("right_x_max_practical_m"))
        ),
        "right_xy_max_practical_m": (
            None
            if approach.get("right_xy_max_practical_m") is None
            or approach.get("right_xy_max_practical_m") == ""
            else float(approach.get("right_xy_max_practical_m"))
        ),
        "skip_home": bool(flags.get("skip_home", False)),
        "skip_return_home": bool(flags.get("skip_return_home", False)),
        "skip_drop": bool(flags.get("skip_drop", False)),
        "skip_via": bool(flags.get("skip_via", False)),
        "preview": bool(flags.get("preview", False)),
        "show_vision": bool(flags.get("show_vision", True)),
    }

    aruco = cfg.get("aruco_yaw") or approach.get("aruco_yaw") or {}
    out["aruco_yaw"] = {
        "enabled": bool(aruco.get("enabled", False)),
        "dictionary": str(aruco.get("dictionary", "DICT_4X4_50")),
        "marker_id": int(aruco.get("marker_id", 0)),
        "marker_size_m": float(aruco.get("marker_size_m", 0.025)),
        "long_axis": str(aruco.get("long_axis", "x")),
        "yaw_offset_deg": float(aruco.get("yaw_offset_deg", 0.0)),
        "require_in_box": bool(aruco.get("require_in_box", True)),
    }

    loop = cfg.get("loop") or {}
    out["loop"] = bool(loop.get("enabled", False))
    out["sort_by"] = str(loop.get("sort_by", "base_xy"))
    out["rescan_each_grasp"] = bool(loop.get("rescan_each_grasp", False))
    out["idle_sec"] = float(loop.get("idle_sec", 2.0))
    out["exit_when_empty"] = bool(loop.get("exit_when_empty", False))
    mg = loop.get("max_grasps")
    out["max_grasps"] = None if mg is None or mg == "" else int(mg)

    # 顶层 log.verbose；默认精简（不打 request JSON / notify UNKNOW）
    out["log_verbose"] = bool((cfg.get("log") or {}).get("verbose", False))

    he = cfg.get("handeye_json")
    if he:
        hp = Path(str(he)).expanduser()
        out["handeye_json"] = hp if hp.is_absolute() else (_EMB / hp)
    else:
        out["handeye_json"] = None

    mock = flags.get("mock_xyz_base")
    if mock is None or mock == "":
        out["mock_xyz_base"] = None
    elif isinstance(mock, (list, tuple)) and len(mock) == 3:
        out["mock_xyz_base"] = ",".join(str(float(x)) for x in mock)
    else:
        out["mock_xyz_base"] = str(mock)

    if pipeline == "yolo":
        y = vision.get("yolo") or {}
        _yolo_default = os.environ.get("YOLO_MODEL", str(_EMB.parent / "eagle_models" / "yolo" / "yolov8s.pt"))
        _yolo_model = str(y.get("model", _yolo_default))
        out["yolo"] = str(_resolve_path(_yolo_model))
        out["class_name"] = str(y.get("class_name", "mouse"))
        out["conf"] = float(y.get("conf", 0.15))
    else:
        loc = vision.get("locate") or {}
        out["text"] = str(loc.get("text", "mouse"))
        out["mode"] = str(loc.get("mode", "phrase"))
        _la_default = os.environ.get("LA_MODEL_PATH", str(_EMB.parent / "eagle_models" / "LocateAnything-3B"))
        _la_model = str(loc.get("model", _la_default))
        out["model"] = str(_resolve_path(_la_model))
        out["vlm_backend"] = str(loc.get("vlm_backend", "local"))
        out["vlm_server"] = str(loc.get("vlm_server", "http://127.0.0.1:8765"))
        out["vlm_api_key"] = str(loc.get("vlm_api_key", ""))
        out["vlm_timeout"] = float(loc.get("vlm_timeout", 120.0))
        out["infer_scale"] = float(loc.get("infer_scale", 0.6))
        # 中间帧追踪（仅 locate 抓取管线）
        tr = loc.get("tracker") or vision.get("tracker") or {}
        if isinstance(tr, str):
            tr = {"kind": tr}
        kind = str(tr.get("kind", "none")).strip().lower()
        out["tracker_kind"] = kind
        out["tracker"] = {
            "kind": kind,
            "ostrack_path": str(tr.get("ostrack_path", os.environ.get("OSTRACK_DIR", "~/OSTrack"))),
            "checkpoint": str(
                tr.get(
                    "checkpoint",
                    os.environ.get(
                        "OSTRACK_CHECKPOINT",
                        "",
                    ),
                )
                or ""
            ),
            "config": str(tr.get("config", "vitb_256_mae_ce_32x4_ep300")),
            "device": str(tr.get("device", "cuda")),
        }

    return out


def movep_duration(args: Any, label: str) -> float:
    if "rotate yaw" in label or "move+rotate yaw" in label:
        # 原地转爪比平移更吃时长；单独可配，默认比 Y 对齐更慢
        dedicated = getattr(args, "time_movep_rotate_yaw", None)
        if dedicated is not None:
            return float(dedicated)
        base = float(getattr(args, "time_movep_y_align", getattr(args, "movep_time", 5.0)))
        return max(base, base * 1.4)
    if (
        "Y-align" in label
        or "Y-to-long" in label
        or "keep X" in label
        or "Lateral-align" in label
        or "keep approach" in label
        or "Y-to-rect" in label
        or "Y-align on rect" in label
        or "pre-approach" in label
    ):
        return float(getattr(args, "time_movep_y_align", getattr(args, "movep_time", 5.0)))
    return float(getattr(args, "time_movep_grasp", getattr(args, "movep_time", 5.0)))


def close_opening_pct(args: Any, width_m: float | None = None) -> float:
    """闭合开口度(0–100)。

    close_from_short_side 且有短边宽：opening% = (width×ratio / max_open_m)×100，再钳位。
    否则用固定 close_pct。
    """
    fallback = float(getattr(args, "close_pct", 50.0))
    use_w = bool(getattr(args, "close_from_short_side", False))
    w = float(width_m) if width_m is not None else 0.0
    if not use_w or w <= 1e-6:
        return max(0.0, min(100.0, fallback))

    max_open = float(getattr(args, "claw_max_open_m", 0.08))
    if max_open <= 1e-6:
        return max(0.0, min(100.0, fallback))
    ratio = float(getattr(args, "close_short_ratio", 0.7))
    gap_m = w * ratio
    pct = (gap_m / max_open) * 100.0
    lo = float(getattr(args, "close_pct_min", 5.0))
    hi = float(getattr(args, "close_pct_max", 95.0))
    if lo > hi:
        lo, hi = hi, lo
    pct = max(lo, min(hi, pct))
    return float(pct)
