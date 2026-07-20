"""Mock 实现 — 无硬件离线测试。"""
from __future__ import annotations

import numpy as np

from ..interface import ArmController, ArmSide, HandController
from ..core.joints import DEFAULT_HOME_Q, G1_23_ARM_DOF
from ..core.log import info as _info

Dex3_Num_Motors = 7


class MockArm(ArmController):
    """模拟机械臂，内存关节状态。"""

    def __init__(self, home_q=None):
        self._q = np.asarray(home_q if home_q is not None else DEFAULT_HOME_Q, dtype=float)
        _info("[mock arm] 已就绪（无硬件）")

    def get_q(self) -> np.ndarray:
        return self._q.copy()

    def fk(self) -> dict | None:
        # Mock 无 IK，返回简单占位
        return {
            "left": {"xyz": np.array([0.3, 0.15, 0.8]), "T": np.eye(4)},
            "right": {"xyz": np.array([0.3, -0.15, 0.8]), "T": np.eye(4)},
        }

    def movej(
        self,
        q_target,
        duration_s: float = 2.0,
        arm: ArmSide = "both",
        wait: bool = True,
    ) -> bool:
        q_tgt = np.asarray(q_target, dtype=float).reshape(-1)
        if q_tgt.shape[0] == 5:
            full = self._q.copy()
            if arm == "left":
                full[:5] = q_tgt
            elif arm == "right":
                full[5:] = q_tgt
            q_tgt = full
        assert q_tgt.shape[0] == G1_23_ARM_DOF
        _info(f"[mock arm] movej L={list(q_tgt[:5].round(3))} R={list(q_tgt[5:].round(3))}")
        self._q = q_tgt.copy()
        return True

    def movep(
        self,
        left_xyz=None,
        right_xyz=None,
        left_quat_xyzw=None,
        right_quat_xyzw=None,
        left_T=None,
        right_T=None,
        duration_s: float = 2.0,
        keep_other: bool = True,
    ) -> bool:
        xyz = right_xyz if right_xyz is not None else (
            left_xyz if left_xyz is not None else [0.3, -0.15, 0.8]
        )
        _info(f"[mock arm] movep xyz={[round(float(v), 3) for v in xyz[:3]]}")
        return True

    def go_home(self, duration_s: float = 2.0, home_q=None) -> bool:
        q = np.asarray(home_q if home_q is not None else DEFAULT_HOME_Q, dtype=float)
        return self.movej(q, duration_s=duration_s)

    def close(self) -> None:
        """Mock 无资源需释放。"""
        pass


class MockHand(HandController):
    """模拟灵巧手，内存状态。"""

    def __init__(self, hand: str = "right"):
        self.hand = hand
        self._left_q = np.zeros(Dex3_Num_Motors)
        self._right_q = np.zeros(Dex3_Num_Motors)
        self._gripping = False
        _info(f"[mock hand] 已就绪 hand={hand}")

    def get_state(self) -> tuple[np.ndarray, np.ndarray]:
        return self._left_q.copy(), self._right_q.copy()

    def open(self) -> None:
        self._gripping = False
        _info("[mock hand] open")

    def grasp_box(self) -> None:
        self._gripping = True
        self._right_q = np.array([0.0, 0.6, 0.9, 0.7, 0.9, 0.7, 0.9])
        _info("[mock hand] grasp_box")

    def release(self) -> None:
        self.open()

    def close(self) -> None:
        """Mock 无资源需释放。"""
        pass
