#!/usr/bin/env python3
"""只读读取 TRON2 关节角（上层 WebSocket request_get_joint_state，不发送运动指令）。

用法（工作目录 Embodied/）：
    conda activate locateanything
    python tool/tron_read_joint_state_ws.py --accid DACH_TRON2A_130

或：bash tool/read_joints.sh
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

# SDK / 手册顺序：左臂7 + 右臂7 + 头部2
JOINT_NAMES_16 = [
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
    "head_pitch_Joint",
    "head_yaw_Joint",
]


def main() -> int:
    parser = argparse.ArgumentParser(description="Read-only TRON2 joint state via WebSocket")
    parser.add_argument("--ip", default="10.192.1.2")
    parser.add_argument("--port", type=int, default=5000)
    parser.add_argument("--accid", default="DACH_TRON2A_130")
    parser.add_argument("--timeout", type=float, default=8.0)
    args = parser.parse_args()

    url = f"ws://{args.ip}:{args.port}"
    req = {
        "accid": args.accid,
        "title": "request_get_joint_state",
        "timestamp": int(time.time() * 1000),
        "guid": uuid.uuid4().hex,
        "data": {},
    }

    print(f"[info] connect {url} (read-only query)")
    ws = websocket.create_connection(url, timeout=args.timeout)
    try:
        ws.send(json.dumps(req))
        deadline = time.time() + args.timeout
        while time.time() < deadline:
            raw = ws.recv()
            msg = json.loads(raw)
            title = msg.get("title", "")
            if title == "response_get_joint_state":
                data = msg.get("data", {})
                names = data.get("names") or []
                q = data.get("q", [])
                dq = data.get("dq", [])
                print(f"[info] accid={msg.get('accid')}")
                print("\n=== joint state (rad) ===")
                for i in range(len(q)):
                    name = names[i] if i < len(names) else JOINT_NAMES_16[i]
                    print(f"  [{i:2d}] {name:28s}  q={q[i]:+.4f}  dq={dq[i] if i < len(dq) else 0:+.4f}")
                print(f"\n[ok] result={data.get('result')}")
                return 0
            if title == "notify_robot_info":
                print(f"[notify] accid={msg.get('accid')} status={msg.get('data', {}).get('status')}")
    finally:
        ws.close()

    print("[error] no response_get_joint_state received", file=sys.stderr)
    return 2


if __name__ == "__main__":
    raise SystemExit(main())
