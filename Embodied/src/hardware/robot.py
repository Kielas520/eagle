"""TRON2 机器人 WebSocket 通信 + TF 变换 + 位姿算法。

合并自:
  - ros_ws/src/tron_sim_pkg/tron_sim_pkg/tron_ws_joints.py
  - lib/tf_frame_xyz.py
  - lib/object_pose_algorithm.py
  - tool/tron_read_tcp_ws.py
  - tool/tron_movej_ws.py / tron_movep_ws.py
"""
from __future__ import annotations

import json
import math
import time
import uuid
from typing import Any

import numpy as np

try:
    import websocket
except ImportError:
    raise ImportError("pip install websocket-client") from None

# ── ROS TF（可选）───────────────────────────────────────────────────
try:
    import rclpy
    from rclpy.duration import Duration
    from rclpy.time import Time
    from tf2_ros import Buffer, TransformListener

    TF_AVAILABLE = True
except ImportError:
    TF_AVAILABLE = False

# ── WebSocket 通信 ─────────────────────────────────────────────────

JOINT_NAMES_16 = [
    "proximal_pitch_L_Joint", "proximal_roll_L_Joint", "proximal_yaw_L_Joint",
    "elbow_L_Joint", "wrist_yaw_L_Joint", "wrist_pitch_L_Joint", "wrist_roll_L_Joint",
    "proximal_pitch_R_Joint", "proximal_roll_R_Joint", "proximal_yaw_R_Joint",
    "elbow_R_Joint", "wrist_yaw_R_Joint", "wrist_pitch_R_Joint", "wrist_roll_R_Joint",
    "head_pitch_Joint", "head_yaw_Joint",
]

TITLE_JOINTS = "request_get_joint_state"
TITLE_MOVE_POSE = "request_get_move_pose"
TITLE_MOVEJ = "request_move_j"
TITLE_MOVEP = "request_move_p"


def _ws_request(ip: str, port: int, accid: str, title: str, timeout: float, data: dict | None = None) -> dict[str, Any]:
    url = f"ws://{ip}:{port}"
    req = {"accid": accid, "title": title, "timestamp": int(time.time() * 1000),
           "guid": uuid.uuid4().hex, "data": data or {}}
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


# ── 关节 ────────────────────────────────────────────────────────────

def fetch_joints(
    ip: str = "10.192.1.2", port: int = 5000,
    accid: str = "DACH_TRON2A_130", timeout: float = 5.0,
) -> dict[str, float]:
    """返回 {关节名: rad}。"""
    data = _ws_request(ip, port, accid, TITLE_JOINTS, timeout)
    names = data.get("names") or JOINT_NAMES_16
    q = data.get("q", [])
    return {names[i]: float(q[i]) for i in range(min(len(q), min(len(names), len(JOINT_NAMES_16))))}


# ── TCP 位姿 ────────────────────────────────────────────────────────

def fetch_tcp(
    ip: str = "10.192.1.2", port: int = 5000,
    accid: str = "DACH_TRON2A_130", arm: str = "right", timeout: float = 5.0,
) -> dict[str, Any]:
    """读 TCP (base_Link): position + quat_wxyz + 4x4 matrix。"""
    data = _ws_request(ip, port, accid, TITLE_MOVE_POSE, timeout)
    pos = [float(data[f"{arm}_position"][i]) for i in range(3)]
    quat_wxyz = [float(data[f"{arm}_quat"][i]) for i in range(4)]
    T = _matrix_from_wxyz(pos, quat_wxyz)
    return {"position": pos, "quat_wxyz": quat_wxyz, "T_base_tcp": T, "arm": arm}


# ── 运动指令 ────────────────────────────────────────────────────────

def send_movej(
    ip: str = "10.192.1.2", port: int = 5000,
    accid: str = "DACH_TRON2A_130", arm: str = "right",
    joints: list[float] | None = None, dry_run: bool = True, timeout: float = 10.0,
) -> bool:
    """关节空间移动。dry_run=True 仅打印不发送。"""
    data = {"joints": joints or [], "arm": arm}
    if dry_run:
        print(f"[dry-run] movej {arm}: {data['joints']}")
        return True
    _ws_request(ip, port, accid, TITLE_MOVEJ, timeout, data)
    return True


def send_movep(
    ip: str = "10.192.1.2", port: int = 5000,
    accid: str = "DACH_TRON2A_130", arm: str = "right",
    position: list[float] | None = None, quat_wxyz: list[float] | None = None,
    dry_run: bool = True, timeout: float = 10.0,
) -> bool:
    """笛卡尔移动。"""
    data = {"arm": arm, "position": position or [], "quat": quat_wxyz or []}
    if dry_run:
        print(f"[dry-run] movep {arm}: pos={position} quat={quat_wxyz}")
        return True
    _ws_request(ip, port, accid, TITLE_MOVEP, timeout, data)
    return True


# ── 位姿工具 ────────────────────────────────────────────────────────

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


def matrix_to_wxyz(T: np.ndarray) -> tuple[list[float], list[float]]:
    """4x4 → pos[3], quat[w,x,y,z]。"""
    from object_pose_algorithm import (  # type: ignore[import-not-found]
        matrix_to_pose as _mtp,
    )
    # 简单实现，不依赖外部
    pos = T[:3, 3].tolist()
    r = T[:3, :3]
    trace = float(np.trace(r))
    if trace > 0.0:
        s = math.sqrt(trace + 1.0) * 2.0
        qw, qx = 0.25 * s, (r[2, 1] - r[1, 2]) / s
        qy, qz = (r[0, 2] - r[2, 0]) / s, (r[1, 0] - r[0, 1]) / s
    elif r[0, 0] > r[1, 1] and r[0, 0] > r[2, 2]:
        s = math.sqrt(1.0 + r[0, 0] - r[1, 1] - r[2, 2]) * 2.0
        qw, qx = (r[2, 1] - r[1, 2]) / s, 0.25 * s
        qy, qz = (r[0, 1] + r[1, 0]) / s, (r[0, 2] + r[2, 0]) / s
    elif r[1, 1] > r[2, 2]:
        s = math.sqrt(1.0 + r[1, 1] - r[0, 0] - r[2, 2]) * 2.0
        qw, qx = (r[0, 2] - r[2, 0]) / s, (r[0, 1] + r[1, 0]) / s
        qy, qz = 0.25 * s, (r[1, 2] + r[2, 1]) / s
    else:
        s = math.sqrt(1.0 + r[2, 2] - r[0, 0] - r[1, 1]) * 2.0
        qw, qx = (r[1, 0] - r[0, 1]) / s, (r[0, 2] + r[2, 0]) / s
        qy, qz = (r[1, 2] + r[2, 1]) / s, 0.25 * s
    quat = np.array([qw, qx, qy, qz])
    quat /= np.linalg.norm(quat) + 1e-12
    return pos, quat.tolist()


# ── TF 变换（ROS2 可选）─────────────────────────────────────────────

class CamToBaseTransformer:
    """监听 TF，将相机系 XYZ 转到 base_Link。"""

    def __init__(self, node: Any, *, target_frame: str = "base_Link",
                 source_frames: tuple[str, ...] = ("rgb_camera_link", "camera_color_optical_frame")) -> None:
        if not TF_AVAILABLE:
            raise RuntimeError("tf2_ros 不可用")
        self._node = node
        self._target = target_frame
        self._sources = source_frames
        self._buffer = Buffer(cache_time=Duration(seconds=30.0))
        self._listener = TransformListener(self._buffer, node)
        self._active_source: str | None = None
        self._warned = False

    @property
    def target_frame(self) -> str: return self._target

    @property
    def source_frame(self) -> str | None: return self._active_source

    def _resolve_source(self) -> str | None:
        if self._active_source is not None:
            return self._active_source
        for src in self._sources:
            try:
                self._buffer.lookup_transform(self._target, src, Time())
                self._active_source = src
                return src
            except Exception:
                continue
        return None

    def transform(self, xyz_list: list[tuple[float, float, float] | None]) -> list[tuple[float, float, float] | None] | None:
        rclpy.spin_once(self._node, timeout_sec=0)
        src = self._resolve_source()
        if src is None:
            return None
        try:
            tf = self._buffer.lookup_transform(self._target, src, Time())
        except Exception:
            return None
        tr, rot = tf.transform.translation, tf.transform.rotation
        t = np.array([tr.x, tr.y, tr.z], dtype=np.float64)
        out = []
        qvec = np.array([rot.x, rot.y, rot.z], dtype=np.float64)
        for xyz in xyz_list:
            if xyz is None:
                out.append(None); continue
            v = np.array(xyz, dtype=np.float64)
            uv = np.cross(qvec, v)
            uuv = np.cross(qvec, uv)
            pb = v + 2.0 * (rot.w * uv + uuv) + t
            out.append((float(pb[0]), float(pb[1]), float(pb[2])))
        return out
