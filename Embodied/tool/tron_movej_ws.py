#!/usr/bin/env python3
"""TRON2 MoveJ：经上层 WebSocket 发送 request_movej（会驱动真实手臂）。

⚠️  运行前确认周围无障碍、急停可达。默认只 dry-run；真机运动必须加 --yes。

目标关节与 read_joints.sh / request_get_joint_state 同序（rad）：
  [0:7]  左臂  [7:14] 右臂  （头部不进 MoveJ；若传入 16 维会自动丢掉头 2）

示例（工作目录 Embodied/）：
  # 只打印将要发送的 JSON，不连机器人（默认）
  python tool/tron_movej_ws.py --arm right --joints '-0.3183,-0.0284,0.0038,-0.7413,0.0128,0.0741,-0.1000'

  # 或用 14/16 维完整列表（--arm right 时只替换右臂，左臂读当前保持）
  python tool/tron_movej_ws.py --arm both --joints '...' --dry-run

  # 真机执行（须显式 --yes）
  bash tool/movej.sh --arm right --joints '-0.3183,-0.0284,0.0038,-0.7413,0.0128,0.0741,-0.1000' --yes
"""
from __future__ import annotations

import argparse
import json
import sys
import time
import uuid

try:
    import websocket
except ImportError:
    print("pip install websocket-client", file=sys.stderr)
    raise

TITLE_GET = "request_get_joint_state"
TITLE_GET_RESP = "response_get_joint_state"
TITLE_MOVEJ = "request_movej"
TITLE_MOVEJ_RESP = "response_movej"

JOINT_NAMES_14 = [
    "proximal_pitch_L_Joint",
    "proximal_roll_L_Joint",
    "proximal_yaw_L_Joint",
    "elbow_L_Joint",
    "wrist_yaw_L_Joint",
    "wrist_pitch_L_Joint",
    "wrist_roll_L_Joint",
    "proximal_pitch_R_Joint",
    "proximal_roll_R_Joint",
    "proximal_yaw_R_Joint",
    "elbow_R_Joint",
    "wrist_yaw_R_Joint",
    "wrist_pitch_R_Joint",
    "wrist_roll_R_Joint",
]

# SDK 手册 3.6.1：左臂上到下 → 右臂上到下
LIMIT_UPPER = [
    2.6005, 3.1940, 1.4835, 0.2618, 1.3963, 0.7854, 1.5708,
    2.6005, 0.2618, 3.6652, 0.2618, 1.7453, 0.7854, 1.5708,
]
LIMIT_LOWER = [
    -3.1416, -0.2618, -3.6652, -2.6180, -1.7453, -0.7854, -1.5708,
    -3.1416, -3.1940, -1.4835, -2.6180, -1.3963, -0.7854, -1.5708,
]

# 用户 2026-07-14 用 read_joints.sh 保存的姿态（右臂为目标；左臂接近零位）
PRESET_20260714 = [
    -0.0055, 0.0001, 0.0025, 0.0003, 0.0116, -0.0114, -0.0134,
    -0.3183, -0.0284, 0.0038, -0.7413, 0.0128, 0.0741, -0.1000,
]


def _make_msg(accid: str, title: str, data: dict) -> dict:
    return {
        "accid": accid,
        "title": title,
        "timestamp": int(time.time() * 1000),
        "guid": uuid.uuid4().hex,
        "data": data,
    }


def _recv_until(ws, expect_title: str, guid: str | None, timeout: float) -> dict | None:
    deadline = time.time() + timeout
    while time.time() < deadline:
        msg = json.loads(ws.recv())
        if msg.get("title") == "notify_robot_info":
            print(f"[notify] accid={msg.get('accid')} status={msg.get('data', {}).get('status')}")
            continue
        if msg.get("title") != expect_title:
            continue
        if guid is not None and msg.get("guid") != guid:
            continue
        return msg
    return None


def _parse_joints(text: str) -> list[float]:
    parts = [p.strip() for p in text.replace("\n", ",").split(",") if p.strip()]
    try:
        vals = [float(p) for p in parts]
    except ValueError as exc:
        raise argparse.ArgumentTypeError(f"无法解析关节角: {exc}") from exc
    if len(vals) not in (7, 14, 16):
        raise argparse.ArgumentTypeError(
            f"需要 7（单臂）/ 14（双臂）/ 16（含头，头会被丢弃）个值，当前 {len(vals)}"
        )
    if len(vals) == 16:
        vals = vals[:14]
    return vals


def _check_limits(joint: list[float]) -> list[str]:
    errs: list[str] = []
    for i, q in enumerate(joint):
        lo, hi = LIMIT_LOWER[i], LIMIT_UPPER[i]
        if q < lo - 1e-6 or q > hi + 1e-6:
            errs.append(
                f"  [{i:2d}] {JOINT_NAMES_14[i]:28s}  q={q:+.4f}  "
                f"不在 [{lo:+.4f}, {hi:+.4f}]"
            )
    return errs


def _print_joints(joint: list[float], prefix: str = "") -> None:
    print(f"{prefix}=== MoveJ target (14 rad) ===")
    for i, q in enumerate(joint):
        side = "L" if i < 7 else "R"
        print(f"{prefix}  [{i:2d}] ({side}) {JOINT_NAMES_14[i]:28s}  q={q:+.4f}")


def fetch_current_joints(ws, accid: str, timeout: float) -> list[float]:
    req = _make_msg(accid, TITLE_GET, {})
    ws.send(json.dumps(req))
    resp = _recv_until(ws, TITLE_GET_RESP, req["guid"], timeout)
    if resp is None:
        raise RuntimeError("未收到 response_get_joint_state")
    q = list(resp.get("data", {}).get("q") or [])
    if len(q) < 14:
        raise RuntimeError(f"关节维数异常: {len(q)}")
    return [float(x) for x in q[:14]]


def build_target(arm: str, joints: list[float], current: list[float] | None) -> list[float]:
    if arm == "both":
        if len(joints) != 14:
            raise ValueError("--arm both 需要 14（或 16）维关节角")
        return list(joints)

    if len(joints) == 14:
        target_arm = joints[0:7] if arm == "left" else joints[7:14]
    elif len(joints) == 7:
        target_arm = joints
    else:
        raise ValueError(f"--arm {arm} 需要 7 或 14/16 维，当前 {len(joints)}")

    if current is None:
        raise ValueError(f"--arm {arm} 需要当前关节以保持另一侧；请去掉 --dry-run 或不使用仅本地拼装")

    out = list(current)
    if arm == "left":
        out[0:7] = target_arm
    else:
        out[7:14] = target_arm
    return out


def main() -> int:
    parser = argparse.ArgumentParser(
        description="TRON2 request_movej（需 --yes 才真正发送）"
    )
    parser.add_argument("--ip", default="10.192.1.2")
    parser.add_argument("--port", type=int, default=5000)
    parser.add_argument("--accid", default="DACH_TRON2A_130")
    parser.add_argument("--timeout", type=float, default=10.0)
    parser.add_argument(
        "--time",
        type=float,
        default=5.0,
        dest="duration",
        help="运动时间（秒），默认 5",
    )
    parser.add_argument(
        "--arm",
        choices=("left", "right", "both"),
        default="right",
        help="left/right：另一侧保持当前角；both：完整 14 维",
    )
    src = parser.add_mutually_exclusive_group()
    src.add_argument(
        "--joints",
        type=_parse_joints,
        help="逗号分隔：7（单臂）/ 14（双臂）/ 16（含头）",
    )
    src.add_argument(
        "--preset",
        choices=("20260714",),
        help="内置预设：20260714 = 用户 read_joints 捕获的姿态",
    )
    src.add_argument(
        "--from-json",
        metavar="PATH",
        help='JSON 文件，需含 "joint": [14 floats] 或顶层数组',
    )
    parser.add_argument(
        "--dry-run",
        action="store_true",
        help="只打印将发送内容（单臂时若无当前角则以 0 占位另一侧，并标注）",
    )
    parser.add_argument(
        "--yes",
        action="store_true",
        help="确认发送到真机（缺省不运动）",
    )
    args = parser.parse_args()

    if args.joints is not None:
        joints_in = args.joints
    elif args.preset == "20260714":
        joints_in = list(PRESET_20260714)
    elif args.from_json:
        with open(args.from_json, encoding="utf-8") as f:
            data = json.load(f)
        raw = data["joint"] if isinstance(data, dict) and "joint" in data else data
        joints_in = _parse_joints(",".join(str(x) for x in raw))
    else:
        # 默认用用户提供的抓取姿态预设，避免误传空目标
        joints_in = list(PRESET_20260714)
        print("[info] 未指定 --joints/--preset/--from-json，使用预设 20260714")

    do_send = bool(args.yes) and not args.dry_run
    if not args.yes and not args.dry_run:
        print("[info] 未加 --yes，自动 dry-run（不会运动）")
        args.dry_run = True

    url = f"ws://{args.ip}:{args.port}"
    current: list[float] | None = None

    if args.arm in ("left", "right") and not args.dry_run:
        print(f"[info] connect {url}（先读当前关节以保持另一侧）")
        ws = websocket.create_connection(url, timeout=args.timeout)
        try:
            current = fetch_current_joints(ws, args.accid, args.timeout)
            print("[info] 已读取当前 14 关节")
            target = build_target(args.arm, joints_in, current)
            _print_joints(target)
            errs = _check_limits(target)
            if errs:
                print("[error] 目标超限位，中止：", file=sys.stderr)
                print("\n".join(errs), file=sys.stderr)
                return 3

            if not do_send:
                print("[dry-run] 未发送 request_movej")
                return 0

            print(
                f"\n⚠️  即将 MoveJ：arm={args.arm} time={args.duration}s "
                f"accid={args.accid}"
            )
            req = _make_msg(
                args.accid,
                TITLE_MOVEJ,
                {"time": float(args.duration), "joint": target},
            )
            print(json.dumps(req, indent=2, ensure_ascii=False))
            ws.send(json.dumps(req))
            resp = _recv_until(ws, TITLE_MOVEJ_RESP, req["guid"], args.timeout)
            if resp is None:
                print("[error] 未收到 response_movej", file=sys.stderr)
                return 2
            result = (resp.get("data") or {}).get("result")
            print(f"[ok] response_movej result={result}")
            return 0 if result == "success" else 1
        finally:
            ws.close()

    # dry-run 或 --arm both
    if args.arm in ("left", "right"):
        placeholder = [0.0] * 14
        print(
            "[warn] dry-run 单臂模式：另一侧暂以 0 占位显示；"
            "真机执行时会读取当前角再拼装"
        )
        try:
            target = build_target(args.arm, joints_in, placeholder)
        except ValueError:
            # 若传入完整 14 维，dry-run 也可直接显示
            if len(joints_in) == 14:
                target = list(joints_in)
            else:
                raise
    else:
        target = build_target("both", joints_in if len(joints_in) == 14 else joints_in, None)

    _print_joints(target)
    errs = _check_limits(target)
    if errs:
        print("[error] 目标超限位：", file=sys.stderr)
        print("\n".join(errs), file=sys.stderr)
        return 3

    req = _make_msg(
        args.accid,
        TITLE_MOVEJ,
        {"time": float(args.duration), "joint": target},
    )
    print("\n--- request_movej ---")
    print(json.dumps(req, indent=2, ensure_ascii=False))

    if args.dry_run or not do_send:
        print("\n[dry-run] 未连接机器人、未发送。真机请追加 --yes")
        return 0

    print(f"[info] connect {url}")
    ws = websocket.create_connection(url, timeout=args.timeout)
    try:
        if args.arm != "both":
            # 正常不应走到这里（上面已处理）
            current = fetch_current_joints(ws, args.accid, args.timeout)
            target = build_target(args.arm, joints_in, current)
            req = _make_msg(
                args.accid,
                TITLE_MOVEJ,
                {"time": float(args.duration), "joint": target},
            )
        print(f"⚠️  发送 MoveJ arm={args.arm} time={args.duration}s")
        ws.send(json.dumps(req))
        resp = _recv_until(ws, TITLE_MOVEJ_RESP, req["guid"], args.timeout)
        if resp is None:
            print("[error] 未收到 response_movej", file=sys.stderr)
            return 2
        result = (resp.get("data") or {}).get("result")
        print(f"[ok] response_movej result={result}")
        return 0 if result == "success" else 1
    finally:
        ws.close()


if __name__ == "__main__":
    raise SystemExit(main())
