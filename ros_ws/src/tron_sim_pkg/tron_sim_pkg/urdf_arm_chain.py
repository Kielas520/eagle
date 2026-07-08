"""从 URDF 解析运动链，提供 FK 与数值 IK（仅依赖 numpy/scipy）。"""

from __future__ import annotations

import math
import xml.etree.ElementTree as ET
from dataclasses import dataclass
from typing import Iterable

import numpy as np
from scipy.optimize import least_squares


@dataclass
class JointSpec:
    name: str
    parent: str
    child: str
    joint_type: str
    xyz: np.ndarray
    rpy: np.ndarray
    axis: np.ndarray
    lower: float
    upper: float


def _parse_vec3(text: str) -> np.ndarray:
    parts = [float(x) for x in text.split()]
    return np.array(parts, dtype=float)


def _rpy_matrix(rpy: np.ndarray) -> np.ndarray:
    roll, pitch, yaw = rpy
    cx, sx = math.cos(roll), math.sin(roll)
    cy, sy = math.cos(pitch), math.sin(pitch)
    cz, sz = math.cos(yaw), math.sin(yaw)
    rx = np.array([[1, 0, 0], [0, cx, -sx], [0, sx, cx]])
    ry = np.array([[cy, 0, sy], [0, 1, 0], [-sy, 0, cy]])
    rz = np.array([[cz, -sz, 0], [sz, cz, 0], [0, 0, 1]])
    return rz @ ry @ rx


def _origin_transform(xyz: np.ndarray, rpy: np.ndarray) -> np.ndarray:
    t = np.eye(4)
    t[:3, :3] = _rpy_matrix(rpy)
    t[:3, 3] = xyz
    return t


def _axis_angle_matrix(axis: np.ndarray, angle: float) -> np.ndarray:
    axis = axis / (np.linalg.norm(axis) + 1e-12)
    x, y, z = axis
    c, s = math.cos(angle), math.sin(angle)
    t = 1.0 - c
    return np.array(
        [
            [t * x * x + c, t * x * y - s * z, t * x * z + s * y],
            [t * x * y + s * z, t * y * y + c, t * y * z - s * x],
            [t * x * z - s * y, t * y * z + s * x, t * z * z + c],
        ]
    )


def _joint_motion_transform(spec: JointSpec, q: float) -> np.ndarray:
    t = _origin_transform(spec.xyz, spec.rpy)
    if spec.joint_type == "revolute":
        rot = np.eye(4)
        rot[:3, :3] = _axis_angle_matrix(spec.axis, q)
        return t @ rot
    if spec.joint_type == "fixed":
        return t
    raise ValueError(f"unsupported joint type: {spec.joint_type}")


def _rotation_error(r_current: np.ndarray, r_target: np.ndarray) -> np.ndarray:
    r_err = r_target @ r_current.T
    angle = math.acos(max(-1.0, min(1.0, (np.trace(r_err) - 1.0) * 0.5)))
    if angle < 1e-8:
        return np.zeros(3)
    axis = np.array(
        [
            r_err[2, 1] - r_err[1, 2],
            r_err[0, 2] - r_err[2, 0],
            r_err[1, 0] - r_err[0, 1],
        ]
    )
    axis_norm = np.linalg.norm(axis)
    if axis_norm < 1e-12:
        return np.zeros(3)
    return axis / axis_norm * angle


def pose_to_matrix(position: Iterable[float], quat_xyzw: Iterable[float]) -> np.ndarray:
    x, y, z = position
    qx, qy, qz, qw = quat_xyzw
    xx, yy, zz = qx * qx, qy * qy, qz * qz
    xy, xz, yz = qx * qy, qx * qz, qy * qz
    wx, wy, wz = qw * qx, qw * qy, qw * qz
    t = np.eye(4)
    t[:3, :3] = np.array(
        [
            [1 - 2 * (yy + zz), 2 * (xy - wz), 2 * (xz + wy)],
            [2 * (xy + wz), 1 - 2 * (xx + zz), 2 * (yz - wx)],
            [2 * (xz - wy), 2 * (yz + wx), 1 - 2 * (xx + yy)],
        ]
    )
    t[:3, 3] = [x, y, z]
    return t


def matrix_to_pose(T: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """4x4 齐次矩阵 → (xyz, quat_xyzw)。"""
    pos = T[:3, 3].copy()
    r = T[:3, :3]
    trace = float(np.trace(r))
    if trace > 0.0:
        s = math.sqrt(trace + 1.0) * 2.0
        qw = 0.25 * s
        qx = (r[2, 1] - r[1, 2]) / s
        qy = (r[0, 2] - r[2, 0]) / s
        qz = (r[1, 0] - r[0, 1]) / s
    elif r[0, 0] > r[1, 1] and r[0, 0] > r[2, 2]:
        s = math.sqrt(1.0 + r[0, 0] - r[1, 1] - r[2, 2]) * 2.0
        qw = (r[2, 1] - r[1, 2]) / s
        qx = 0.25 * s
        qy = (r[0, 1] + r[1, 0]) / s
        qz = (r[0, 2] + r[2, 0]) / s
    elif r[1, 1] > r[2, 2]:
        s = math.sqrt(1.0 + r[1, 1] - r[0, 0] - r[2, 2]) * 2.0
        qw = (r[0, 2] - r[2, 0]) / s
        qx = (r[0, 1] + r[1, 0]) / s
        qy = 0.25 * s
        qz = (r[1, 2] + r[2, 1]) / s
    else:
        s = math.sqrt(1.0 + r[2, 2] - r[0, 0] - r[1, 1]) * 2.0
        qw = (r[1, 0] - r[0, 1]) / s
        qx = (r[0, 2] + r[2, 0]) / s
        qy = (r[1, 2] + r[2, 1]) / s
        qz = 0.25 * s
    quat = np.array([qx, qy, qz, qw])
    quat /= np.linalg.norm(quat) + 1e-12
    return pos, quat


class UrdfArmChain:
    def __init__(self, urdf_path: str, base_link: str, tip_link: str, arm_joint_names: list[str]) -> None:
        self.base_link = base_link
        self.tip_link = tip_link
        self.arm_joint_names = list(arm_joint_names)
        self._joint_specs = self._load_joint_specs(urdf_path)
        self._chain = self._build_chain()
        lowers, uppers = [], []
        for name in self.arm_joint_names:
            spec = self._joint_specs[name]
            lowers.append(spec.lower)
            uppers.append(spec.upper)
        self.lower_bounds = np.array(lowers)
        self.upper_bounds = np.array(uppers)

    def _load_joint_specs(self, urdf_path: str) -> dict[str, JointSpec]:
        root = ET.parse(urdf_path).getroot()
        specs: dict[str, JointSpec] = {}
        for joint in root.findall("joint"):
            name = joint.attrib["name"]
            jtype = joint.attrib["type"]
            parent = joint.find("parent").attrib["link"]
            child = joint.find("child").attrib["link"]
            origin = joint.find("origin")
            xyz = _parse_vec3(origin.attrib.get("xyz", "0 0 0"))
            rpy = _parse_vec3(origin.attrib.get("rpy", "0 0 0"))
            axis_el = joint.find("axis")
            axis = _parse_vec3(axis_el.attrib.get("xyz", "0 0 1")) if axis_el is not None else np.array([0.0, 0.0, 1.0])
            lower, upper = -math.pi, math.pi
            limit = joint.find("limit")
            if limit is not None:
                lower = float(limit.attrib.get("lower", lower))
                upper = float(limit.attrib.get("upper", upper))
            specs[name] = JointSpec(name, parent, child, jtype, xyz, rpy, axis, lower, upper)
        return specs

    def _build_chain(self) -> list[JointSpec | str]:
        parent_map = {spec.child: spec for spec in self._joint_specs.values()}
        chain_rev: list[JointSpec | str] = []
        link = self.tip_link
        while link != self.base_link:
            if link not in parent_map:
                raise ValueError(f"cannot reach {self.base_link} from {self.tip_link}, stuck at {link}")
            spec = parent_map[link]
            chain_rev.append(spec)
            link = spec.parent
        chain_rev.reverse()
        return chain_rev

    def fk(self, arm_q: np.ndarray) -> np.ndarray:
        q_map = {name: float(val) for name, val in zip(self.arm_joint_names, arm_q)}
        t = np.eye(4)
        for item in self._chain:
            spec = item
            if spec.joint_type == "fixed":
                t = t @ _joint_motion_transform(spec, 0.0)
            elif spec.name in q_map:
                t = t @ _joint_motion_transform(spec, q_map[spec.name])
            else:
                t = t @ _joint_motion_transform(spec, 0.0)
        return t

    def ik(
        self,
        target: np.ndarray,
        seed: np.ndarray,
        *,
        pos_weight: float = 1.0,
        rot_weight: float = 0.35,
    ) -> tuple[np.ndarray, bool, float]:
        seed = np.clip(seed, self.lower_bounds, self.upper_bounds)

        def residual(q: np.ndarray) -> np.ndarray:
            current = self.fk(q)
            pos_err = (current[:3, 3] - target[:3, 3]) * pos_weight
            rot_err = _rotation_error(current[:3, :3], target[:3, :3]) * rot_weight
            return np.concatenate([pos_err, rot_err])

        result = least_squares(
            residual,
            seed,
            bounds=(self.lower_bounds, self.upper_bounds),
            max_nfev=200,
            ftol=1e-8,
            xtol=1e-8,
        )
        err = float(np.linalg.norm(result.fun))
        ok = err < 0.03 and result.success
        return result.x, ok, err

    def ik_robust(
        self,
        target: np.ndarray,
        seed: np.ndarray,
        *,
        pos_only_fallback: bool = True,
    ) -> tuple[np.ndarray, bool, float]:
        """多初值 IK；必要时保持当前姿态仅求解位置。"""
        seed = np.clip(seed, self.lower_bounds, self.upper_bounds)
        candidates = [
            seed,
            np.zeros_like(seed),
            seed * 0.5,
            np.clip(seed + 0.15, self.lower_bounds, self.upper_bounds),
            np.clip(seed - 0.15, self.lower_bounds, self.upper_bounds),
        ]
        best_q, best_ok, best_err = seed, False, float("inf")
        for s in candidates:
            q, ok, err = self.ik(target, s)
            if ok and err < best_err:
                best_q, best_ok, best_err = q, ok, err
        if best_ok:
            return best_q, True, best_err

        if pos_only_fallback:
            hold_rot = self.fk(seed)
            target_pos = target.copy()
            target_pos[:3, :3] = hold_rot[:3, :3]
            for s in candidates:
                q, ok, err = self.ik(target_pos, s, rot_weight=0.05)
                if ok and err < best_err:
                    best_q, best_ok, best_err = q, ok, err

        return best_q, best_ok, best_err
