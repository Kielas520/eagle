"""robot 包的对外接口。只定义 Protocol，不实现。"""
from __future__ import annotations

from typing import Literal, Protocol, runtime_checkable

import numpy as np

ArmSide = Literal["both", "left", "right"]


@runtime_checkable
class ArmController(Protocol):
    """机械臂抽象接口。core 只依赖这个 Protocol，不知道硬件实现。"""

    def movej(
        self,
        q_target,
        duration_s: float = 2.0,
        arm: ArmSide = "both",
        wait: bool = True,
    ) -> bool:
        """关节空间运动。"""
        ...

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
        """笛卡尔运动：IK → movej。未指定的一侧默认保持当前 FK 位姿。"""
        ...

    def go_home(self, duration_s: float = 2.0, home_q=None) -> bool:
        """回到 home 关节位。"""
        ...

    def get_q(self) -> np.ndarray:
        """获取当前关节角。"""
        ...

    def fk(self) -> dict | None:
        """正运动学：返回左右 EE 的 xyz 与 4x4 矩阵。"""
        ...


@runtime_checkable
class HandController(Protocol):
    """灵巧手抽象接口。"""

    def open(self) -> None:
        """张开手。"""
        ...

    def grasp_box(self) -> None:
        """捏取纸盒。"""
        ...

    def release(self) -> None:
        """松开手（同 open）。"""
        ...

    def get_state(self) -> tuple[np.ndarray, np.ndarray]:
        """返回 (left_q, right_q) 各 7 维。"""
        ...
