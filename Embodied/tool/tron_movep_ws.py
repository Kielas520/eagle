#!/usr/bin/env python3
"""TRON2 MoveP：经上层 WebSocket 发送 request_movep（会驱动真实手臂）。

⚠️  默认 dry-run，绝不私自发指令。真机运动必须显式加 --yes。

与 get_move_pose / read_tcp.sh 同一坐标系：
  pos = [LEFT xyz(3) + quat_wxyz(4) + RIGHT xyz(3) + quat_wxyz(4)]

第一阶段：手动摆姿 → read_tcp 存 JSON → 拉开后 movep 回放验证通道。
第二阶段再换 YOLO/Locate 的 TCP（须已变换到 base + MoveP 系）。

示例：
  # 只打印（默认 / 无 --yes）
  bash tool/movep.sh --from-json /tmp/tcp.json --arm right

  # 真机（须许可后再加 --yes，本仓库代理不会擅自执行）
  bash tool/movep.sh --from-json /tmp/tcp.json --arm right --time 5 --yes
"""
from __future__ import annotations

import argparse
import json
import sys
import time
import uuid
from pathlib import Path

try:
    import websocket
except ImportError:
    print("pip install websocket-client", file=sys.stderr)
    raise

TITLE_GET = "request_get_move_pose"
TITLE_GET_RESP = "response_get_move_pose"
TITLE_MOVEP = "request_movep"
TITLE_MOVEP_RESP = "response_movep"

# SDK 3.6.3 MoveP 工作空间 [x_min,x_max], [y_min,y_max], [z_min,z_max]
WS_LEFT = ((0.250, 0.732), (-0.213, 0.900), (-0.673, 0.5))
WS_RIGHT = ((0.250, 0.732), (-0.900, 0.213), (-0.673, 0.5))

# 非目标臂若自然下垂会超出 MoveP 工作区；固件可能 result=success 却不动。
# --hold-rest 时用手册示例附近的可发送休息姿（不会刻意「下垂」）。
REST_LEFT = {
    "position": [0.40, 0.20, -0.35],
    "quat_wxyz": [0.70, 0.0, -0.71, 0.0],
}
REST_RIGHT = {
    "position": [0.40, -0.20, -0.35],
    "quat_wxyz": [0.70, 0.0, -0.71, 0.0],
}


def _make_msg(accid: str, title: str, data: dict | None = None) -> dict:
    return {
        "accid": accid,
        "title": title,
        "timestamp": int(time.time() * 1000),
        "guid": uuid.uuid4().hex,
        "data": data or {},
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


def _check_xyz(arm: str, pos: list[float], limits: tuple) -> list[str]:
    errs: list[str] = []
    names = ("x", "y", "z")
    for i, name in enumerate(names):
        lo, hi = limits[i]
        v = pos[i]
        if v < lo - 1e-6 or v > hi + 1e-6:
            errs.append(f"  {arm} {name}={v:+.4f} 不在 [{lo:+.3f}, {hi:+.3f}]")
    return errs


def _norm_quat_wxyz(q: list[float]) -> list[float]:
    n = sum(x * x for x in q) ** 0.5
    if n < 1e-9:
        raise ValueError("四元数范数过小")
    return [x / n for x in q]


def _load_target(path: str) -> dict:
    data = json.loads(Path(path).expanduser().read_text(encoding="utf-8"))
    if "left" in data and "right" in data:
        return {
            "left_position": [float(x) for x in data["left"]["position"]],
            "left_quat_wxyz": _norm_quat_wxyz([float(x) for x in data["left"]["quat_wxyz"]]),
            "right_position": [float(x) for x in data["right"]["position"]],
            "right_quat_wxyz": _norm_quat_wxyz([float(x) for x in data["right"]["quat_wxyz"]]),
        }
    if "pos14" in data and len(data["pos14"]) == 14:
        p = [float(x) for x in data["pos14"]]
        return {
            "left_position": p[0:3],
            "left_quat_wxyz": _norm_quat_wxyz(p[3:7]),
            "right_position": p[7:10],
            "right_quat_wxyz": _norm_quat_wxyz(p[10:14]),
        }
    raise ValueError("JSON 需含 left/right 或 pos14(14 floats)")


def _fetch_current(ws, accid: str, timeout: float) -> dict:
    req = _make_msg(accid, TITLE_GET, {})
    ws.send(json.dumps(req))
    resp = _recv_until(ws, TITLE_GET_RESP, req["guid"], timeout)
    if resp is None:
        raise RuntimeError("未收到 response_get_move_pose")
    data = resp.get("data") or {}
    if data.get("result") != "success":
        raise RuntimeError(f"get_move_pose failed: {data}")
    return {
        "left_position": [float(x) for x in data["left_position"]],
        "left_quat_wxyz": [float(x) for x in data["left_quat"]],
        "right_position": [float(x) for x in data["right_position"]],
        "right_quat_wxyz": [float(x) for x in data["right_quat"]],
    }


def _build_pos14(arm: str, target: dict, current: dict | None) -> list[float]:
    if arm == "both":
        left_p, left_q = target["left_position"], target["left_quat_wxyz"]
        right_p, right_q = target["right_position"], target["right_quat_wxyz"]
    else:
        if current is None:
            raise ValueError(f"--arm {arm} 需要当前另一侧 TCP（真机执行时会自动读取）")
        if arm == "left":
            left_p, left_q = target["left_position"], target["left_quat_wxyz"]
            right_p, right_q = current["right_position"], current["right_quat_wxyz"]
        else:
            left_p, left_q = current["left_position"], current["left_quat_wxyz"]
            right_p, right_q = target["right_position"], target["right_quat_wxyz"]
    return list(left_p) + list(left_q) + list(right_p) + list(right_q)


def _print_pos14(pos: list[float]) -> None:
    print("=== MoveP target pos14 ===")
    print(f"  LEFT  xyz={pos[0:3]}")
    print(f"  LEFT  quat_wxyz={pos[3:7]}")
    print(f"  RIGHT xyz={pos[7:10]}")
    print(f"  RIGHT quat_wxyz={pos[10:14]}")


def _xyz_dist(a: list[float], b: list[float]) -> float:
    return sum((float(a[i]) - float(b[i])) ** 2 for i in range(3)) ** 0.5


def _print_delta(arm: str, cur: list[float], tgt: list[float]) -> float:
    d = _xyz_dist(cur, tgt)
    print(
        f"[delta] {arm} 当前→目标 |Δxyz|={d:.4f} m  "
        f"cur={list(cur)}  tgt={list(tgt)}"
    )
    if d < 0.02:
        print(
            f"[warn] {arm} 目标与当前距离 < 2 cm，MoveP 成功后看起来会「不动」——"
            "请先把该臂拖开再回放"
        )
    return d


def main() -> int:
    parser = argparse.ArgumentParser(description="TRON2 request_movep（需 --yes 才真正发送）")
    parser.add_argument("--ip", default="10.192.1.2")
    parser.add_argument("--port", type=int, default=5000)
    parser.add_argument("--accid", default="DACH_TRON2A_130")
    parser.add_argument("--timeout", type=float, default=10.0)
    parser.add_argument("--time", type=float, default=5.0, dest="duration", help="运动时间（秒）")
    parser.add_argument("--arm", choices=("left", "right", "both"), default="right")
    parser.add_argument("--from-json", required=True, help="read_tcp.sh --save 的 JSON")
    parser.add_argument(
        "--hold-rest",
        action="store_true",
        help="单臂模式：非目标臂不用当前下垂，改用工作区内休息姿（更易让固件真正执行）",
    )
    parser.add_argument("--dry-run", action="store_true", help="只打印，不发送")
    parser.add_argument("--yes", action="store_true", help="确认发送到真机")
    args = parser.parse_args()

    target = _load_target(args.from_json)
    do_send = bool(args.yes) and not args.dry_run
    if not args.yes and not args.dry_run:
        print("[info] 未加 --yes，自动 dry-run（不会运动）")
        args.dry_run = True

    # 工作空间检查（目标臂）
    errs: list[str] = []
    if args.arm in ("left", "both"):
        errs += _check_xyz("LEFT", target["left_position"], WS_LEFT)
    if args.arm in ("right", "both"):
        errs += _check_xyz("RIGHT", target["right_position"], WS_RIGHT)
    if errs:
        print("[error] 目标超出 MoveP 工作空间：", file=sys.stderr)
        print("\n".join(errs), file=sys.stderr)
        return 3

    url = f"ws://{args.ip}:{args.port}"

    if args.dry_run or not do_send:
        if args.arm != "both":
            print(
                f"[warn] dry-run --arm {args.arm}：预览用 JSON 内双臂记录；"
                "真机 --yes 时会读当前并保持非目标侧"
            )
        pos14 = _build_pos14("both", target, None)
        _print_pos14(pos14)
        req = _make_msg(
            args.accid,
            TITLE_MOVEP,
            {"time": float(args.duration), "pos": pos14},
        )
        print("\n--- request_movep ---")
        print(json.dumps(req, indent=2, ensure_ascii=False))
        print("\n[dry-run] 未发送。真机请在获许可后显式追加 --yes")
        return 0

    # 真机：必须 --yes
    print(f"[info] connect {url}")
    print("⚠️  即将发送 MoveP（真机运动）。确认周围安全、急停可达。")
    ws = websocket.create_connection(url, timeout=args.timeout)
    try:
        current = _fetch_current(ws, args.accid, args.timeout)
        print("[info] 已读取当前双臂 TCP")

        hold = dict(current)
        if args.arm != "both" and args.hold_rest:
            if args.arm == "right":
                hold["left_position"] = list(REST_LEFT["position"])
                hold["left_quat_wxyz"] = _norm_quat_wxyz(list(REST_LEFT["quat_wxyz"]))
                print("[info] --hold-rest：左手用工作区内休息姿（非自然下垂）")
            else:
                hold["right_position"] = list(REST_RIGHT["position"])
                hold["right_quat_wxyz"] = _norm_quat_wxyz(list(REST_RIGHT["quat_wxyz"]))
                print("[info] --hold-rest：右手用工作区内休息姿（非自然下垂）")

        if args.arm == "both":
            pos14 = _build_pos14("both", target, None)
            _print_delta("LEFT", current["left_position"], target["left_position"])
            _print_delta("RIGHT", current["right_position"], target["right_position"])
        elif args.arm == "right":
            pos14 = _build_pos14("right", target, hold)
            _print_delta("RIGHT", current["right_position"], target["right_position"])
        else:
            pos14 = _build_pos14("left", target, hold)
            _print_delta("LEFT", current["left_position"], target["left_position"])

        _print_pos14(pos14)

        errs = []
        if args.arm in ("left", "both") or args.hold_rest:
            errs += _check_xyz("LEFT", pos14[0:3], WS_LEFT)
        if args.arm in ("right", "both") or args.hold_rest:
            errs += _check_xyz("RIGHT", pos14[7:10], WS_RIGHT)
        if errs:
            print("[error] 目标臂超出 MoveP 工作空间：", file=sys.stderr)
            print("\n".join(errs), file=sys.stderr)
            return 3

        if args.arm != "both" and not args.hold_rest:
            hold_errs: list[str] = []
            if args.arm == "right":
                hold_errs = _check_xyz("LEFT(保持)", pos14[0:3], WS_LEFT)
            else:
                hold_errs = _check_xyz("RIGHT(保持)", pos14[7:10], WS_RIGHT)
            if hold_errs:
                print("[error] 非目标臂当前姿在 MoveP 工作空间外（自然下垂常见）：", file=sys.stderr)
                print("\n".join(hold_errs), file=sys.stderr)
                print(
                    "[error] 固件会对整包 pos 做限位：此时常 result=success 但目标臂也不动。\n"
                    "  做法1（推荐单臂 MoveP）: 加 --hold-rest"
                    "（非目标臂会收到工作区内休息姿，不再保持下垂）\n"
                    "  做法2: --arm both，双手都给工作区内目标\n"
                    "  做法3: 用 movej 只改目标臂关节（另一侧保持当前关节下垂）",
                    file=sys.stderr,
                )
                return 4

        req = _make_msg(
            args.accid,
            TITLE_MOVEP,
            {"time": float(args.duration), "pos": pos14},
        )
        print(json.dumps(req, indent=2, ensure_ascii=False))
        ws.send(json.dumps(req))
        resp = _recv_until(ws, TITLE_MOVEP_RESP, req["guid"], args.timeout)
        if resp is None:
            print("[error] 未收到 response_movep", file=sys.stderr)
            return 2
        result = (resp.get("data") or {}).get("result")
        print(f"[ok] response_movep result={result}")
        if result != "success":
            return 1

        wait_s = max(0.5, float(args.duration) + 0.3)
        print(f"[info] 等待 {wait_s:.1f}s 后回读 TCP，核对是否真动了…")
        time.sleep(wait_s)
        after = _fetch_current(ws, args.accid, args.timeout)
        if args.arm in ("right", "both"):
            d = _xyz_dist(current["right_position"], after["right_position"])
            print(f"[verify] RIGHT 发送前后 |Δxyz|={d:.4f} m  now={after['right_position']}")
            if d < 0.01:
                print(
                    "[warn] 右手几乎未位移。常见原因：\n"
                    "  1) 手臂本来就在目标附近（先手动拖开再 movep）\n"
                    "  2) 左手下垂越界 → 固件空成功（加 --hold-rest 再试）\n"
                    "  3) 处于空闲/阻尼未真正跟轨迹（遥控器确认高层开发模式）"
                )
        if args.arm in ("left", "both"):
            d = _xyz_dist(current["left_position"], after["left_position"])
            print(f"[verify] LEFT  发送前后 |Δxyz|={d:.4f} m  now={after['left_position']}")
        return 0
    finally:
        ws.close()


if __name__ == "__main__":
    raise SystemExit(main())
