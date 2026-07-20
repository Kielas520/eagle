#!/usr/bin/env python3
"""TRON2 逐际二指夹爪开合测试（上层 WebSocket request_set_limx_2fclaw_cmd）。

⚠️  会驱动真实夹爪运动。运行前确认周围无障碍物，急停按钮可达。

用法（工作目录 Embodied/）：
    conda activate locateanything
    python tool/tron_test_gripper_ws.py --action open --yes
    python tool/tron_test_gripper_ws.py --action close --yes
    python tool/tron_test_gripper_ws.py --action cycle --cycles 2 --hold 2 --yes
    python tool/tron_test_gripper_ws.py --left-opening 30 --right-opening 30 --yes

仅查看将发送的 JSON（不连接机器人）：
    python tool/tron_test_gripper_ws.py --action open --dry-run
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

TITLE_GET = "request_get_limx_2fclaw_state"
TITLE_GET_RESP = "response_get_limx_2fclaw_state"
TITLE_SET = "request_set_limx_2fclaw_cmd"
TITLE_SET_RESP = "response_set_limx_2fclaw_cmd"


def _make_msg(accid: str, title: str, data: dict) -> dict:
    return {
        "accid": accid,
        "title": title,
        "timestamp": int(time.time() * 1000),
        "guid": uuid.uuid4().hex,
        "data": data,
    }


def _print_state(data: dict, prefix: str = "") -> None:
    print(f"{prefix}=== LimX 2F claw state ===")
    for side in ("left", "right"):
        print(
            f"{prefix}  {side:5s}  opening={data.get(f'{side}_opening', 'n/a')}  "
            f"speed={data.get(f'{side}_speed', 'n/a')}  "
            f"force={data.get(f'{side}_force', 'n/a')}"
        )
    print(f"{prefix}[state] result={data.get('result')}")


def _recv_until(ws, expect_title: str, guid: str | None, timeout: float) -> dict | None:
    deadline = time.time() + timeout
    while time.time() < deadline:
        msg = json.loads(ws.recv())
        if msg.get("title") == "notify_robot_info":
            print(f"[notify] accid={msg.get('accid')}")
            continue
        if msg.get("title") != expect_title:
            continue
        if guid is not None and msg.get("guid") != guid:
            continue
        return msg
    return None


def get_gripper_state(ws, accid: str, timeout: float) -> dict | None:
    req = _make_msg(accid, TITLE_GET, {})
    ws.send(json.dumps(req))
    resp = _recv_until(ws, TITLE_GET_RESP, req["guid"], timeout)
    return resp.get("data") if resp else None


def set_gripper_cmd(
    ws,
    accid: str,
    *,
    left_opening: float | None = None,
    right_opening: float | None = None,
    speed: float = 50.0,
    force: float = 50.0,
    timeout: float = 8.0,
) -> tuple[dict, dict]:
    data: dict[str, float] = {}
    if left_opening is not None:
        data["left_opening"] = left_opening
        data["left_speed"] = speed
        data["left_force"] = force
    if right_opening is not None:
        data["right_opening"] = right_opening
        data["right_speed"] = speed
        data["right_force"] = force
    if not data:
        raise ValueError("至少指定 left_opening 或 right_opening")

    req = _make_msg(accid, TITLE_SET, data)
    ws.send(json.dumps(req))
    resp = _recv_until(ws, TITLE_SET_RESP, req["guid"], timeout)
    if resp is None:
        raise TimeoutError(f"timeout waiting for {TITLE_SET_RESP}")
    return req, resp


def _clamp_opening(value: float) -> float:
    return max(0.0, min(100.0, value))


def _confirm(args: argparse.Namespace) -> bool:
    if args.dry_run:
        return True
    if args.yes:
        return True
    print(
        "\n⚠️  将发送夹爪控制指令（真实运动）。"
        "请确认周围无障碍物、夹爪下方无手指，且急停可达。"
    )
    ans = input("输入 yes 继续: ").strip().lower()
    return ans == "yes"


def _resolve_targets(args: argparse.Namespace) -> list[tuple[str, float | None, float | None]]:
    """返回 [(label, left_opening, right_opening), ...]"""
    if args.action == "open":
        opening = args.opening if args.opening is not None else 80.0
        return [("张开", opening, opening)]
    if args.action == "close":
        return [("闭合", 0.0, 0.0)]
    if args.action == "cycle":
        o = args.opening if args.opening is not None else 60.0
        return [
            ("闭合", 0.0, 0.0),
            ("张开", o, o),
        ]
    if args.left_opening is not None or args.right_opening is not None:
        label = f"左={args.left_opening} 右={args.right_opening}"
        return [(label, args.left_opening, args.right_opening)]
    raise SystemExit("请指定 --action {open,close,cycle} 或 --left-opening / --right-opening")


def main() -> int:
    parser = argparse.ArgumentParser(description="TRON2 二指夹爪开合测试（WebSocket）")
    parser.add_argument("--ip", default="10.192.1.2")
    parser.add_argument("--port", type=int, default=5000)
    parser.add_argument("--accid", default="DACH_TRON2A_130")
    parser.add_argument("--timeout", type=float, default=8.0)
    parser.add_argument("--action", choices=("open", "close", "cycle"), default=None)
    parser.add_argument("--opening", type=float, default=None, help="open/cycle 时的开口度，默认 80/60")
    parser.add_argument("--left-opening", type=float, default=None, metavar="PCT")
    parser.add_argument("--right-opening", type=float, default=None, metavar="PCT")
    parser.add_argument("--speed", type=float, default=50.0, help="0-100，默认 50")
    parser.add_argument("--force", type=float, default=50.0, help="0-100，默认 50")
    parser.add_argument("--hold", type=float, default=2.0, help="每步动作后等待秒数")
    parser.add_argument("--cycles", type=int, default=1, help="cycle 重复次数")
    parser.add_argument("--yes", action="store_true", help="跳过交互确认")
    parser.add_argument("--dry-run", action="store_true", help="仅打印将发送的指令，不连接机器人")
    args = parser.parse_args()

    if args.action is None and args.left_opening is None and args.right_opening is None:
        parser.error("请指定 --action 或 --left-opening / --right-opening")

    steps = _resolve_targets(args)
    if args.action == "cycle" and args.cycles > 1:
        steps = steps * args.cycles

    if args.dry_run:
        for i, (label, left, right) in enumerate(steps, 1):
            payload = {}
            if left is not None:
                payload.update(
                    {
                        "left_opening": _clamp_opening(left),
                        "left_speed": args.speed,
                        "left_force": args.force,
                    }
                )
            if right is not None:
                payload.update(
                    {
                        "right_opening": _clamp_opening(right),
                        "right_speed": args.speed,
                        "right_force": args.force,
                    }
                )
            print(f"[dry-run] step {i}/{len(steps)} {label}")
            print(json.dumps(_make_msg(args.accid, TITLE_SET, payload), indent=2, ensure_ascii=False))
        return 0

    if not _confirm(args):
        print("[cancel] 未确认，已退出")
        return 1

    url = f"ws://{args.ip}:{args.port}"
    print(f"[info] connect {url} accid={args.accid}")
    ws = websocket.create_connection(url, timeout=args.timeout)
    try:
        before = get_gripper_state(ws, args.accid, args.timeout)
        if before:
            print("\n--- 动作前 ---")
            _print_state(before)

        for i, (label, left, right) in enumerate(steps, 1):
            left_v = None if left is None else _clamp_opening(left)
            right_v = None if right is None else _clamp_opening(right)
            print(f"\n[cmd] step {i}/{len(steps)}: {label}  left={left_v}  right={right_v}  "
                  f"speed={args.speed}  force={args.force}")
            req, resp = set_gripper_cmd(
                ws,
                args.accid,
                left_opening=left_v,
                right_opening=right_v,
                speed=args.speed,
                force=args.force,
                timeout=args.timeout,
            )
            result = resp.get("data", {}).get("result")
            print(f"[ok] response result={result}  guid={req['guid'][:8]}...")
            if result != "success":
                print("[warn] 控制未返回 success，请检查机器人状态", file=sys.stderr)
            if args.hold > 0 and i < len(steps):
                time.sleep(args.hold)

        after = get_gripper_state(ws, args.accid, args.timeout)
        if after:
            print("\n--- 动作后 ---")
            _print_state(after)
        return 0
    finally:
        ws.close()


if __name__ == "__main__":
    raise SystemExit(main())
