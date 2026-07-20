"""配置加载：YAML + 环境变量覆盖。

环境变量前缀: HAND_EYE_
  - 扁平 key: 用 __ 分隔嵌套，例 HAND_EYE_CAMERA__SERIAL
  - 嵌套 key: 例 HAND_EYE_ROBOT__IP
"""
from __future__ import annotations

import os
from pathlib import Path
from typing import Any

import yaml


def load_config(path: str | Path | None = None) -> dict[str, Any]:
    """加载配置：默认 YAML → 环境变量覆盖。"""
    if path is None:
        path = Path(__file__).parent / "defaults.yaml"
    elif isinstance(path, str):
        path = Path(path)

    with open(path, encoding="utf-8") as f:
        config: dict[str, Any] = yaml.safe_load(f)

    # 环境变量覆盖（HAND_EYE_ 前缀）
    prefix = "HAND_EYE_"
    for key, val in os.environ.items():
        if not key.startswith(prefix):
            continue
        config_key = key[len(prefix):].lower().replace("__", ".")
        _set_nested(config, config_key, _coerce(val))

    return config


def _set_nested(d: dict, key: str, val: Any) -> None:
    """设置嵌套字典值，用 . 分隔，如 camera.serial。"""
    parts = key.split(".")
    for p in parts[:-1]:
        if p not in d:
            d[p] = {}
        d = d[p]
    d[parts[-1]] = val


def _coerce(s: str) -> str | int | float | bool:
    if s.lower() in ("true", "yes"):
        return True
    if s.lower() in ("false", "no"):
        return False
    try:
        return int(s)
    except ValueError:
        pass
    try:
        return float(s)
    except ValueError:
        pass
    return s
