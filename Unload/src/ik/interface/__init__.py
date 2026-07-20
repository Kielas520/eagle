"""ik 包的对外接口。只定义 Protocol，不实现。"""
from __future__ import annotations

from typing import Protocol, runtime_checkable

import numpy as np


@runtime_checkable
class IKSolver(Protocol):
    """逆运动学抽象接口。core 只依赖这个 Protocol。"""

    def fk(self, q) -> dict:
        """正运动学：返回左右 EE 的 xyz 与 4x4 矩阵。"""
        ...

    def solve(
        self,
        left_T: np.ndarray | None = None,
        right_T: np.ndarray | None = None,
        q_init: np.ndarray | None = None,
    ) -> tuple[bool, np.ndarray, np.ndarray, dict]:
        """求解 IK。

        Returns:
            ok, q (10,), tau (10,), info dict
        """
        ...
