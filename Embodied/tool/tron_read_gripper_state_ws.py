#!/usr/bin/env python3
"""只读读取 TRON2 逐际二指夹爪状态（上层 WebSocket，不发送控制指令）。

用法：
    conda activate locateanything
    cd ~/eagle/Embodied
    python tool/tron_read_gripper_state_ws.py --accid DACH_TRON2A_130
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


def main() -> int:
    parser = argparse.ArgumentParser(description="Read-only LimX 2F claw state via WebSocket")
    parser.add_argument("--ip", default="10.192.1.2")
    parser.add_argument("--port", type=int, default=5000)
    parser.add_argument("--accid", default="DACH_TRON2A_130")
    parser.add_argument("--timeout", type=float, default=8.0)
    args = parser.parse_args()

    url = f"ws://{args.ip}:{args.port}"
    req = {
        "accid": args.accid,
        "title": "request_get_limx_2fclaw_state",
        "timestamp": int(time.time() * 1000),
        "guid": uuid.uuid4().hex,
        "data": {},
    }

    print(f"[info] connect {url} (read-only: request_get_limx_2fclaw_state)")
    ws = websocket.create_connection(url, timeout=args.timeout)
    try:
        ws.send(json.dumps(req))
        deadline = time.time() + args.timeout
        while time.time() < deadline:
            msg = json.loads(ws.recv())
            title = msg.get("title", "")
            if title == "notify_robot_info":
                print(f"[notify] accid={msg.get('accid')}")
                continue
            if title != "response_get_limx_2fclaw_state":
                continue

            data = msg.get("data", {})
            print("\n=== LimX 2F claw state ===")
            for side in ("left", "right"):
                print(
                    f"  {side:5s}  opening={data.get(f'{side}_opening', 'n/a')}  "
                    f"speed={data.get(f'{side}_speed', 'n/a')}  "
                    f"force={data.get(f'{side}_force', 'n/a')}"
                )
            print(f"\n[ok] result={data.get('result')}  ts={data.get('timestamp')}")
            return 0
    finally:
        ws.close()

    print("[error] no response_get_limx_2fclaw_state received", file=sys.stderr)
    return 2


if __name__ == "__main__":
    raise SystemExit(main())
