#!/usr/bin/env python3
"""只读读取 TRON2 当前关节角度，输出可直接发 JointCmd 的 ros2 topic pub 命令（14 维）。

用法：
    python src/tron_real/test/record_joint.py
    python src/tron_real/test/record_joint.py --log
    python src/tron_real/test/record_joint.py --loop 10 --interval 1
"""
from __future__ import annotations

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
    sys.exit(1)

LOG_DIR = Path(__file__).resolve().parent / "log_joint"
JOINT_CMD_TOPIC = "/executer/joint_cmd"
JOINT_CMD_TYPE = "tron_interfaces/msg/JointCmd"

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
ALL_16_JOINTS = JOINT_NAMES_14 + ["head_pitch_Joint", "head_yaw_Joint"]


def _req(ip, port, accid, title, data=None, timeout=8.0):
    url = f"ws://{ip}:{port}"
    msg = {
        "accid": accid,
        "title": title,
        "timestamp": int(time.time() * 1000),
        "guid": uuid.uuid4().hex,
        "data": data or {},
    }
    ws = websocket.create_connection(url, timeout=timeout)
    try:
        ws.send(json.dumps(msg))
        deadline = time.time() + timeout
        expect = title.replace("request_", "response_", 1)
        while time.time() < deadline:
            resp = json.loads(ws.recv())
            if resp.get("title") == "notify_robot_info":
                continue
            if resp.get("title") != expect:
                continue
            return resp.get("data", {})
        raise TimeoutError(f"no {expect}")
    finally:
        ws.close()


def fetch_joint_data(ip, port, accid, timeout):
    data = _req(ip, port, accid, "request_get_joint_state", timeout=timeout)
    names = data.get("names") or ALL_16_JOINTS
    q_vals = data.get("q", [])
    result = {}
    for i in range(min(len(q_vals), len(names))):
        result[names[i]] = float(q_vals[i])
    return result


def format_cmd(joint_data, mode="track"):
    positions = []
    for name in JOINT_NAMES_14:
        val = joint_data.get(name, 0.0)
        positions.append(f"{val:.6f}")
    pos_str = "[" + ", ".join(positions) + "]"
    return (
        f"ros2 topic pub {JOINT_CMD_TOPIC} {JOINT_CMD_TYPE} "
        f"\"{{positions: {pos_str}, mode: '{mode}'}}\" --once"
    )


def print_cmd(joint_data):
    print("# TRON2 14-joint state")
    for i, name in enumerate(JOINT_NAMES_14):
        val = joint_data.get(name, 0.0)
        side = "L" if i < 7 else "R"
        print(f"#   [{i:2d}] ({side}) {name:28s}  q={val:+.4f}")
    cmd = format_cmd(joint_data)
    print(cmd)
    print()


def main():
    import argparse
    parser = argparse.ArgumentParser(description="读取 TRON2 关节角 → 打印 14 维 ros2 topic pub 命令")
    parser.add_argument("--ip", default="10.192.1.2")
    parser.add_argument("--port", type=int, default=5000)
    parser.add_argument("--accid", default="DACH_TRON2A_130")
    parser.add_argument("--timeout", type=float, default=8.0)
    parser.add_argument("--log", action="store_true", help="追加写入 log_joint/")
    parser.add_argument("--loop", type=int, default=1, help="读取次数")
    parser.add_argument("--interval", type=float, default=1.0, help="间隔秒数")
    args = parser.parse_args()

    if args.log:
        LOG_DIR.mkdir(parents=True, exist_ok=True)

    for i in range(args.loop):
        try:
            joint_data = fetch_joint_data(args.ip, args.port, args.accid, args.timeout)
            print_cmd(joint_data)

            if args.log:
                ts = datetime.now().strftime("%Y%m%d_%H%M%S")
                fpath = LOG_DIR / f"{ts}.txt"
                with open(fpath, "a") as f:
                    f.write(f"# joint state recorded at {ts}\n")
                    cmd = format_cmd(joint_data)
                    f.write(f"{cmd}\n\n")
                print(f"[log_joint] {fpath}")

            if i + 1 < args.loop:
                time.sleep(args.interval)

        except Exception as e:
            print(f"[error] {e}", file=sys.stderr)
            return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
