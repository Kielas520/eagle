"""ik 包默认配置。"""
from __future__ import annotations

import os
from pathlib import Path


def default_urdf_paths() -> tuple[Path, Path]:
    """返回 (urdf_path, model_dir)。"""
    root = Path(os.environ.get("DATA_COLLECTION_ROOT", Path.home() / "data_collection"))
    model_dir = root / "third_party" / "xr_teleoperate" / "assets" / "g1"
    urdf = model_dir / "g1_body23.urdf"
    return urdf, model_dir


def default_cache_path() -> Path:
    root = Path(os.environ.get("UNLOAD_ROOT", Path(__file__).resolve().parents[3]))
    root.mkdir(parents=True, exist_ok=True)
    return root / "log" / "g1_23_model_cache.pkl"
