"""配置加载：YAML defaults + JSON params + 环境变量覆盖。"""
from __future__ import annotations

import json
import os
from pathlib import Path
from typing import Any

import yaml

_EMB = Path(__file__).resolve().parents[2]  # Embodied/


def load_config(yaml_path: str | Path | None = None) -> dict[str, Any]:
    """加载 YAML 默认配置 + grasp_params.json。"""
    if yaml_path is None:
        yaml_path = Path(__file__).parent / "defaults.yaml"
    elif isinstance(yaml_path, str):
        yaml_path = Path(yaml_path)

    with open(yaml_path, encoding="utf-8") as f:
        config: dict[str, Any] = yaml.safe_load(f) or {}

    # 环境变量覆盖
    prefix = "EMBODIED_"
    for key, val in os.environ.items():
        if not key.startswith(prefix):
            continue
        config_key = key[len(prefix):].lower().replace("__", ".")
        _set_nested(config, config_key, _coerce(val))

    # 加载 grasp_params.json
    params_json = config.get("grasp", {}).get("params_json", "config/grasp_params.json")
    params_path = _EMB / params_json
    if params_path.is_file():
        config["grasp_params"] = json.loads(params_path.read_text(encoding="utf-8"))

    # 加载 home.json
    home_json = config.get("grasp", {}).get("home_json", "config/home.json")
    home_path = _EMB / home_json
    if home_path.is_file():
        config["home"] = json.loads(home_path.read_text(encoding="utf-8"))

    return config


def get_grasp_params(config: dict) -> dict:
    """获取抓取参数（兼容旧 grasp_params.py 返回格式）。"""
    from grasp_params import load_grasp_params  # type: ignore[import-not-found]

    return load_grasp_params()


def _set_nested(d: dict, key: str, val: Any) -> None:
    parts = key.split(".")
    for p in parts[:-1]:
        d = d.setdefault(p, {})
    d[parts[-1]] = val


def _coerce(s: str) -> str | int | float | bool:
    if s.lower() in ("true", "yes"): return True
    if s.lower() in ("false", "no"): return False
    try: return int(s)
    except ValueError: pass
    try: return float(s)
    except ValueError: pass
    return s
