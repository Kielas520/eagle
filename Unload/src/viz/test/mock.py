"""Mock 可视化后端 — 什么都不画，啥也不干。"""
from __future__ import annotations

import numpy as np


class MockViz:
    def set_arm_q(self, q14) -> None:
        pass

    def draw_tcp_axes(self, xyz, T_4x4) -> None:
        pass

    def set_hand_q(self, left7, right7) -> None:
        pass

    @property
    def is_open(self) -> bool:
        return True

    def close(self) -> None:
        pass
