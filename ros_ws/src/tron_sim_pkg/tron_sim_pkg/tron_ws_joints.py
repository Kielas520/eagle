"""真机 WebSocket 只读关节角（request_get_joint_state）。"""

from __future__ import annotations

import json
import time
import uuid

try:
    import websocket
except ImportError as exc:
    raise ImportError("pip install websocket-client") from exc

# WebSocket 返回顺序（与 read_joints.sh 实测一致）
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


def fetch_joint_state_ws(
    ip: str = "10.192.1.2",
    port: int = 5000,
    accid: str = "DACH_TRON2A_130",
    timeout: float = 8.0,
) -> dict[str, float]:
    """只读查询关节角，返回 {关节名: q(rad)}。"""
    url = f"ws://{ip}:{port}"
    req = {
        "accid": accid,
        "title": "request_get_joint_state",
        "timestamp": int(time.time() * 1000),
        "guid": uuid.uuid4().hex,
        "data": {},
    }
    ws = websocket.create_connection(url, timeout=timeout)
    try:
        ws.send(json.dumps(req))
        deadline = time.time() + timeout
        while time.time() < deadline:
            msg = json.loads(ws.recv())
            if msg.get("title") == "notify_robot_info":
                continue
            if msg.get("title") != "response_get_joint_state":
                continue
            data = msg.get("data", {})
            if data.get("result") != "success":
                raise RuntimeError(f"joint state failed: {data}")
            names = data.get("names") or JOINT_NAMES_16
            q = data.get("q", [])
            return {
                (names[i] if i < len(names) else JOINT_NAMES_16[i]): float(q[i])
                for i in range(min(len(q), len(JOINT_NAMES_16)))
            }
    finally:
        ws.close()
    raise TimeoutError("no response_get_joint_state received")
