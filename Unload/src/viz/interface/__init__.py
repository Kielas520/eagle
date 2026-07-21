"""viz 包对外接口。只定义 Protocol，不实现。"""
from __future__ import annotations

from typing import Protocol

import numpy as np


class VizBackend(Protocol):
    """可视化后端抽象。arm 不知道是 MuJoCo 还是 RViz。"""

    def set_arm_q(self, q14) -> None:
        """刷新当前关节角到可视化。"""
        ...

    def draw_tcp_axes(self, xyz, T_4x4) -> None:
        """在 TCP 位置画坐标系（红X绿Y蓝Z）。"""
        ...

    def set_hand_q(self, left7, right7) -> None:
        """刷新手指关节到可视化。"""
        ...

    @property
    def is_open(self) -> bool:
        """窗口是否还在？"""
        ...

    def close(self) -> None:
        """关闭窗口。"""
        ...
