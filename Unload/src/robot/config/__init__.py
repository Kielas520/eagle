"""robot 包默认配置。"""

from importlib import resources
from pathlib import Path
from typing import Any

import yaml

_defaults: dict[str, Any] | None = None


def load_defaults() -> dict[str, Any]:
    global _defaults
    if _defaults is not None:
        return _defaults
    # 优先从同目录 YAML 读，备用硬编码
    cfg_path = Path(__file__).with_name("defaults.yaml")
    if cfg_path.is_file():
        with open(cfg_path) as f:
            _defaults = yaml.safe_load(f)
    else:
        _defaults = _builtin_defaults()
    return _defaults


def _builtin_defaults() -> dict[str, Any]:
    home = [0.0] * 14
    raise_right = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, -0.4, 0.0, 0.0, 0.6, 0.0, 0.0, 0.0]
    return {
        "robot": {
            "arm": {
                "dof": 14,
                "dof_per_side": 7,
                "control_hz": 50.0,
                "joint_eps": 0.05,
                "velocity_limit": 15.0,
                "workspace": {"x": [0.0, 0.70], "y": [-0.60, 0.60], "z": [0.0, 1.30]},
                "home_q": home,
                "raise_right_q": raise_right,
            },
            "hand": {
                "dof": 7,
                "open_q": [0.0] * 7,
                "grasp_q": [0.0, 0.6, 0.9, 0.7, 0.9, 0.7, 0.9],
            },
        },
    }
