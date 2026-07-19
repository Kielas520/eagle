"""手眼标定求解 + 保存。

方法：Tsai-Lenz (cv2.CALIB_HAND_EYE_TSAI)，eye-to-hand 约定。
  robot_poses:  T_base_tcp     → 用于 calibrateHandEye 的 R_gripper2base / t_gripper2base
  marker_poses: T_cam_marker   → R_target2cam / t_target2cam
  结果:         T_cam_base     （相机在 base 系）

输出 JSON 格式与原 ROS 标定兼容。
"""
from __future__ import annotations

import json
import math
from datetime import datetime
from pathlib import Path

import cv2
import numpy as np

from .schema import CalibrationResult


def solve(robot_poses: list[np.ndarray], marker_poses: list[np.ndarray]) -> CalibrationResult:
    """Tsai-Lenz 手眼标定。"""
    if len(robot_poses) < 3:
        raise ValueError(f"至少需要 3 组采样，当前 {len(robot_poses)} 组")

    R_gb_list, t_gb_list = [], []
    R_tc_list, t_tc_list = [], []

    for R_tcp, R_marker in zip(robot_poses, marker_poses):
        # cv2.calibrateHandEye 实际需要 inv(T_base_tcp) 作为 R_gripper2base
        # 对标 ROS2 handeye_calibration 中 PoseMatrix(pose, inv=True, mode=eye_to_hand)
        T_inv = np.linalg.inv(R_tcp)
        R_gb_list.append(T_inv[:3, :3].copy())
        t_gb_list.append(T_inv[:3, 3].copy())
        R_tc_list.append(R_marker[:3, :3].copy())
        t_tc_list.append(R_marker[:3, 3].copy())

    R_cam2base, t_cam2base = cv2.calibrateHandEye(
        R_gripper2base=R_gb_list,
        t_gripper2base=t_gb_list,
        R_target2cam=R_tc_list,
        t_target2cam=t_tc_list,
        method=cv2.CALIB_HAND_EYE_TSAI,
    )

    T_cam_base = np.eye(4, dtype=np.float64)
    T_cam_base[:3, :3] = R_cam2base
    T_cam_base[:3, 3] = t_cam2base.flatten()

    # 重投影误差
    errors = []
    for R_tcp, R_marker in zip(robot_poses, marker_poses):
        T_est = R_tcp @ np.linalg.inv(R_marker)
        T_calc = np.linalg.inv(T_cam_base)
        errors.append(float(np.linalg.norm(T_est[:3, 3] - T_calc[:3, 3])))
    avg_err = float(np.mean(errors)) if errors else 0.0

    return CalibrationResult(
        T_cam_base=T_cam_base,
        position=T_cam_base[:3, 3].tolist(),
        orientation=_matrix_to_quat_xyzw(T_cam_base),
        reproj_error=avg_err,
        num_samples=len(robot_poses),
    )


def save(result: CalibrationResult, output_dir: str | Path) -> Path:
    """保存标定结果为 JSON，格式兼容原 ROS 标定。"""
    output_dir = Path(output_dir)
    now = datetime.now()
    date_dir = output_dir / now.strftime("%Y-%m-%d")
    date_dir.mkdir(parents=True, exist_ok=True)
    path = date_dir / f"{now.strftime('%Y-%m-%d_%H-%M-%S')}_calibration.json"

    rpy = _quat_to_rpy(result.orientation)
    data = {
        "position": result.position,
        "orientation": result.orientation,
        "rpy": [rpy],
    }
    path.write_text(json.dumps(data, indent=4, ensure_ascii=False) + "\n", encoding="utf-8")
    return path


def _quat_to_rpy(quat_xyzw: list[float]) -> list[float]:
    """四元数 (x, y, z, w) → RPY (roll, pitch, yaw)。"""
    qx, qy, qz, qw = quat_xyzw
    roll = math.atan2(2 * (qw * qx + qy * qz), 1 - 2 * (qx * qx + qy * qy))
    pitch = math.asin(2 * (qw * qy - qz * qx))
    yaw = math.atan2(2 * (qw * qz + qx * qy), 1 - 2 * (qy * qy + qz * qz))
    return [roll, pitch, yaw]


def _matrix_to_quat_xyzw(T: np.ndarray) -> list[float]:
    """4x4 → quaternion (x, y, z, w)，与原 ROS 输出一致。"""
    r = T[:3, :3]
    trace = float(np.trace(r))
    if trace > 0.0:
        s = np.sqrt(trace + 1.0) * 2.0
        qw, qx, qy, qz = 0.25 * s, (r[2, 1] - r[1, 2]) / s, (r[0, 2] - r[2, 0]) / s, (r[1, 0] - r[0, 1]) / s
    elif r[0, 0] > r[1, 1] and r[0, 0] > r[2, 2]:
        s = np.sqrt(1.0 + r[0, 0] - r[1, 1] - r[2, 2]) * 2.0
        qw, qx, qy, qz = (r[2, 1] - r[1, 2]) / s, 0.25 * s, (r[0, 1] + r[1, 0]) / s, (r[0, 2] + r[2, 0]) / s
    elif r[1, 1] > r[2, 2]:
        s = np.sqrt(1.0 + r[1, 1] - r[0, 0] - r[2, 2]) * 2.0
        qw, qx, qy, qz = (r[0, 2] - r[2, 0]) / s, (r[0, 1] + r[1, 0]) / s, 0.25 * s, (r[1, 2] + r[2, 1]) / s
    else:
        s = np.sqrt(1.0 + r[2, 2] - r[0, 0] - r[1, 1]) * 2.0
        qw, qx, qy, qz = (r[1, 0] - r[0, 1]) / s, (r[0, 2] + r[2, 0]) / s, (r[1, 2] + r[2, 1]) / s, 0.25 * s
    quat = np.array([qx, qy, qz, qw])
    quat /= np.linalg.norm(quat) + 1e-12
    return quat.tolist()
