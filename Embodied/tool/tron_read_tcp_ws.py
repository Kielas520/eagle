#!/usr/bin/env python3
"""只读读取 TRON2 双臂 TCP（上层 WebSocket request_get_move_pose）。

与 MoveP 同一坐标系：base 下 xyz(m) + 四元数 wxyz。
用于第一阶段：手动摆姿 → 保存 JSON → 再 movep 回放验证。

用法（工作目录 Embodied/）：
    bash tool/read_tcp.sh
    bash tool/read_tcp.sh --arm right --save /tmp/tcp_right.json
"""
from __future__ import annotations

import argparse
import json
import sys
import time
import uuid
from datetime import datetime
from pathlib import Path

try:
    import websocket
except ImportError:
    print("pip install websocket-client", file=sys.stderr)
    raise

TITLE = "request_get_move_pose"
TITLE_RESP = "response_get_move_pose"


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


def _print_arm(name: str, pos: list[float], quat_wxyz: list[float]) -> None:
    w, x, y, z = quat_wxyz
    print(f"=== {name} TCP (MoveP / get_move_pose) ===")
    print(f"  position xyz (m):  [{pos[0]:+.6f}, {pos[1]:+.6f}, {pos[2]:+.6f}]")
    print(f"  quat wxyz:         [{w:+.6f}, {x:+.6f}, {y:+.6f}, {z:+.6f}]")


def main() -> int:
    parser = argparse.ArgumentParser(description="Read-only TRON2 TCP via WebSocket")
    parser.add_argument("--ip", default="10.192.1.2")
    parser.add_argument("--port", type=int, default=5000)
    parser.add_argument("--accid", default="DACH_TRON2A_130")
    parser.add_argument("--timeout", type=float, default=8.0)
    parser.add_argument(
        "--arm",
        choices=("left", "right", "both"),
        default="both",
        help="打印/保存哪一侧（底层始终同时读到左右）",
    )
    parser.add_argument(
        "--save",
        metavar="PATH",
        help="保存 JSON（供 movep.sh --from-json 使用）",
    )
    args = parser.parse_args()

    url = f"ws://{args.ip}:{args.port}"
    print(f"[info] connect {url} (read-only get_move_pose)")
    ws = websocket.create_connection(url, timeout=args.timeout)
    try:
        req = _make_msg(args.accid, TITLE, {})
        ws.send(json.dumps(req))
        resp = _recv_until(ws, TITLE_RESP, req["guid"], args.timeout)
        if resp is None:
            print("[error] 未收到 response_get_move_pose", file=sys.stderr)
            return 2
        data = resp.get("data") or {}
        if data.get("result") != "success":
            print(f"[error] result={data.get('result')}", file=sys.stderr)
            return 1

        left_pos = [float(x) for x in data["left_position"]]
        left_quat = [float(x) for x in data["left_quat"]]
        right_pos = [float(x) for x in data["right_position"]]
        right_quat = [float(x) for x in data["right_quat"]]

        if args.arm in ("left", "both"):
            _print_arm("LEFT", left_pos, left_quat)
        if args.arm in ("right", "both"):
            _print_arm("RIGHT", right_pos, right_quat)

        out = {
            "schema": "tron2_tcp_v1",
            "source": "request_get_move_pose",
            "note": "与 request_movep 同坐标系；四元数为 wxyz",
            "accid": resp.get("accid", args.accid),
            "saved_at": datetime.now().isoformat(timespec="seconds"),
            "timestamp_ms": int(data.get("timestamp", 0)),
            "left": {"position": left_pos, "quat_wxyz": left_quat},
            "right": {"position": right_pos, "quat_wxyz": right_quat},
            # 兼容 movep 直接拼装
            "pos14": left_pos + left_quat + right_pos + right_quat,
        }

        if args.save:
            path = Path(args.save).expanduser()
            path.parent.mkdir(parents=True, exist_ok=True)
            path.write_text(json.dumps(out, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
            print(f"\n[ok] saved → {path}")
        else:
            print("\n[tip] 加 --save /path/to/tcp.json 可给 movep 回放用")

        print(f"[ok] result=success")
        return 0
    finally:
        ws.close()


if __name__ == "__main__":
    raise SystemExit(main())
