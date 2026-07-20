"""Mock IK — 无 Pinocchio 离线测试。"""
from __future__ import annotations

import numpy as np

from ..interface import IKSolver

G1_23_ARM_DOF = 10


class MockIK(IKSolver):
    """模拟 IK 求解器，返回固定关节解。"""

    def __init__(self):
        self._q = np.zeros(G1_23_ARM_DOF)

    def fk(self, q) -> dict:
        self._q = np.asarray(q, dtype=float).reshape(-1)
        return {
            "left": {"xyz": np.array([0.3, 0.15, 0.8]), "T": np.eye(4)},
            "right": {"xyz": np.array([0.3, -0.15, 0.8]), "T": np.eye(4)},
        }

    def solve(
        self,
        left_T: np.ndarray | None = None,
        right_T: np.ndarray | None = None,
        q_init: np.ndarray | None = None,
    ) -> tuple[bool, np.ndarray, np.ndarray, dict]:
        q = self._q.copy()
        if right_T is not None:
            q[5] += 0.2  # 模拟右臂微调
        info = {
            "pos_err_l_m": 0.0,
            "pos_err_r_m": 0.0,
            "rot_err_l_rad": 0.0,
            "rot_err_r_rad": 0.0,
            "converged": True,
            "reason": "OK",
        }
        return True, q, np.zeros(G1_23_ARM_DOF), info
