"""TRON2 WebSocket TCP 读取 — 硬件实现。

对标原 ROS tron_tcp_pose_publisher 的 sdk_pose 模式：request_get_move_pose 直读。
"""
from __future__ import annotations

import json
import time
import uuid
from typing import Any

import numpy as np

try:
    import websocket
except ImportError:
    raise ImportError("pip install websocket-client") from None


class Tron2Robot:
    """TRON2 双臂机器人 WebSocket 连接。"""

    def __init__(
        self,
        ip: str = "10.192.1.2",
        port: int = 5000,
        accid: str = "DACH_TRON2A_130",
        arm: str = "right",
        timeout: float = 5.0,
    ) -> None:
        self.ip = ip
        self.port = port
        self.accid = accid
        self.arm = arm
        self.timeout = timeout

    # ── RobotProtocol ──────────────────────────────────────────────

    def connect(self) -> None:
        """验证 WebSocket 连通性（发一次请求确认可达）。"""
        self.fetch_tcp()  # 调一次确认连通

    def fetch_tcp(self) -> dict | None:
        try:
            data = _ws_request(self.ip, self.port, self.accid, "request_get_move_pose", self.timeout)
        except Exception:
            return None

        pos = [float(data[f"{self.arm}_position"][i]) for i in range(3)]
        quat_w = data[f"{self.arm}_quat"]
        quat_wxyz = [float(quat_w[i]) for i in range(4)]
        T = _matrix_from_wxyz(pos, quat_wxyz)

        return {
            "position": pos,
            "quat_wxyz": quat_wxyz,
            "T_base_tcp": T,
            "arm": self.arm,
        }

    def disconnect(self) -> None:
        pass  # WebSocket 无状态，每次 fetch_tcp 新建连接


# ── 内部工具 ────────────────────────────────────────────────────────

def _ws_request(ip: str, port: int, accid: str, title: str, timeout: float, data: dict | None = None) -> dict[str, Any]:
    url = f"ws://{ip}:{port}"
    req = {"accid": accid, "title": title, "timestamp": int(time.time() * 1000), "guid": uuid.uuid4().hex, "data": data or {}}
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


def _matrix_from_wxyz(position: list[float], quat_wxyz: list[float]) -> np.ndarray:
    w, x, y, z = (float(v) for v in quat_wxyz)
    px, py, pz = (float(v) for v in position)
    xx, yy, zz = x * x, y * y, z * z
    xy, xz, yz = x * y, x * z, y * z
    wx, wy, wz = w * x, w * y, w * z
    T = np.eye(4, dtype=np.float64)
    T[:3, :3] = np.array([
        [1 - 2 * (yy + zz), 2 * (xy - wz), 2 * (xz + wy)],
        [2 * (xy + wz), 1 - 2 * (xx + zz), 2 * (yz - wx)],
        [2 * (xz - wy), 2 * (yz + wx), 1 - 2 * (xx + yy)],
    ])
    T[:3, 3] = [px, py, pz]
    return T
