"""真机 WebSocket 只读关节角与末端位姿（request_get_joint_state / request_get_move_pose）。"""

from __future__ import annotations

import json
import time
import uuid
from typing import Any

import numpy as np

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


def _ws_request(
    ip: str,
    port: int,
    accid: str,
    title: str,
    timeout: float,
    data: dict | None = None,
) -> dict[str, Any]:
    url = f"ws://{ip}:{port}"
    req = {
        "accid": accid,
        "title": title,
        "timestamp": int(time.time() * 1000),
        "guid": uuid.uuid4().hex,
        "data": data or {},
    }
    ws = websocket.create_connection(url, timeout=timeout)
    try:
        ws.send(json.dumps(req))
        deadline = time.time() + timeout
        expect = title.replace("request_", "response_", 1)
        while time.time() < deadline:
            msg = json.loads(ws.recv())
            if msg.get("title") == "notify_robot_info":
                continue
            if msg.get("title") != expect:
                continue
            payload = msg.get("data", {})
            if payload.get("result") != "success":
                raise RuntimeError(f"{title} failed: {payload}")
            return payload
    finally:
        ws.close()
    raise TimeoutError(f"no {expect} received")


def _ws_request_pair(
    ip: str,
    port: int,
    accid: str,
    requests: list[tuple[str, dict | None]],
    timeout: float,
) -> list[dict[str, Any]]:
    """同一 WebSocket 连接内顺序发送多条只读请求（便于同一时刻对比）。"""
    url = f"ws://{ip}:{port}"
    ws = websocket.create_connection(url, timeout=timeout)
    results: list[dict[str, Any]] = []
    try:
        deadline = time.time() + timeout
        for title, data in requests:
            req = {
                "accid": accid,
                "title": title,
                "timestamp": int(time.time() * 1000),
                "guid": uuid.uuid4().hex,
                "data": data or {},
            }
            ws.send(json.dumps(req))
            expect = title.replace("request_", "response_", 1)
            while time.time() < deadline:
                msg = json.loads(ws.recv())
                if msg.get("title") == "notify_robot_info":
                    continue
                if msg.get("title") != expect:
                    continue
                payload = msg.get("data", {})
                if payload.get("result") != "success":
                    raise RuntimeError(f"{title} failed: {payload}")
                results.append(payload)
                break
            else:
                raise TimeoutError(f"no {expect} received")
        return results
    finally:
        ws.close()


def parse_joint_state_payload(data: dict[str, Any]) -> dict[str, float]:
    names = data.get("names") or JOINT_NAMES_16
    q = data.get("q", [])
    return {
        (names[i] if i < len(names) else JOINT_NAMES_16[i]): float(q[i])
        for i in range(min(len(q), len(JOINT_NAMES_16)))
    }


def parse_move_pose_payload(data: dict[str, Any]) -> dict[str, Any]:
    """SDK 3.6.6 response_get_move_pose → 标准字段。"""
    return {
        "left_position": [float(x) for x in data["left_position"]],
        "left_quat_wxyz": [float(x) for x in data["left_quat"]],
        "right_position": [float(x) for x in data["right_position"]],
        "right_quat_wxyz": [float(x) for x in data["right_quat"]],
        "timestamp_ms": int(data.get("timestamp", 0)),
    }


def sdk_arrays_to_xyzw_quat(quat_wxyz: list[float]) -> np.ndarray:
    w, x, y, z = quat_wxyz
    return np.array([x, y, z, w], dtype=float)


def quat_angle_deg(q_a: np.ndarray, q_b: np.ndarray) -> float:
    qa = q_a / max(np.linalg.norm(q_a), 1e-12)
    qb = q_b / max(np.linalg.norm(q_b), 1e-12)
    dot = float(abs(np.dot(qa, qb)))
    dot = min(1.0, dot)
    return float(np.degrees(2.0 * np.arccos(dot)))


def fetch_joint_state_ws(
    ip: str = "10.192.1.2",
    port: int = 5000,
    accid: str = "DACH_TRON2A_130",
    timeout: float = 8.0,
) -> dict[str, float]:
    """只读查询关节角，返回 {关节名: q(rad)}。"""
    data = _ws_request(ip, port, accid, "request_get_joint_state", timeout)
    return parse_joint_state_payload(data)


def fetch_move_pose_ws(
    ip: str = "10.192.1.2",
    port: int = 5000,
    accid: str = "DACH_TRON2A_130",
    timeout: float = 8.0,
) -> dict[str, Any]:
    """只读 request_get_move_pose（SDK 3.6.6，与 MoveP 同系）。"""
    data = _ws_request(ip, port, accid, "request_get_move_pose", timeout)
    return parse_move_pose_payload(data)


def fetch_tcp_compare_snapshot_ws(
    ip: str = "10.192.1.2",
    port: int = 5000,
    accid: str = "DACH_TRON2A_130",
    timeout: float = 8.0,
) -> tuple[dict[str, float], dict[str, Any]]:
    """同一连接内连续读取关节 + SDK 末端位姿，便于同一姿态对比。"""
    joint_data, move_data = _ws_request_pair(
        ip,
        port,
        accid,
        [
            ("request_get_joint_state", {}),
            ("request_get_move_pose", {}),
        ],
        timeout,
    )
    return parse_joint_state_payload(joint_data), parse_move_pose_payload(move_data)
