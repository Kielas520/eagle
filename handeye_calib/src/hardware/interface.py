"""硬件抽象接口 — Protocol 定义。

手眼标定需要两个硬件：
  - Camera:  取 RGB 帧 + ArUco 检测 → marker 在相机系的 4x4 位姿
  - Robot:   读取当前 TCP → base 系 4x4 位姿

所有硬件实现都必须满足这些 Protocol。
"""
from __future__ import annotations

from typing import Protocol

import numpy as np


class CameraProtocol(Protocol):
    """相机 + ArUco 检测的抽象接口。"""

    def connect(self) -> None:
        """打开相机并初始化检测器。"""
        ...

    def snapshot(self) -> dict | None:
        """捕获一帧，检测 ArUco marker。

        Returns:
            {"T_cam_marker": np.ndarray (4x4), "detected_id": int, "area": float}
            或 None（检测不到 marker）
        """
        ...

    def get_visualization(self) -> np.ndarray | None:
        """返回带标注的 BGR 帧（供终端显示），无新帧时返回 None。"""
        ...

    def disconnect(self) -> None:
        """关闭相机。"""
        ...


class RobotProtocol(Protocol):
    """机器人 TCP 读取的抽象接口。"""

    def connect(self) -> None:
        """确认连接可用。"""
        ...

    def fetch_tcp(self) -> dict | None:
        """读取当前 TCP 位姿。

        Returns:
            {"T_base_tcp": np.ndarray (4x4), "position": [x,y,z],
             "quat_wxyz": [w,x,y,z], "arm": str} 或 None（读取失败）
        """
        ...

    def disconnect(self) -> None:
        """断开连接。"""
        ...
