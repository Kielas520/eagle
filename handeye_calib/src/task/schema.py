"""数据模型。"""
from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np


@dataclass
class Sample:
    """单次采样：一对位姿。"""
    T_base_tcp: np.ndarray    # 4x4, robot TCP in base frame
    T_cam_marker: np.ndarray  # 4x4, marker in camera frame
    index: int = 0


@dataclass
class CalibrationResult:
    """标定结果。"""
    T_cam_base: np.ndarray    # 4x4, camera in base frame (hand-eye)
    position: list[float] = field(default_factory=list)     # [x, y, z]
    orientation: list[float] = field(default_factory=list)  # [x, y, z, w]
    reproj_error: float = 0.0
    num_samples: int = 0
