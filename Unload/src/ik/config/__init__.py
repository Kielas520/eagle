"""ik 包默认配置。"""
from __future__ import annotations

import os
from pathlib import Path


def default_urdf_paths() -> tuple[Path, Path]:
    """返回 (urdf_path, model_dir)。优先项目内 tools/assets/g1/。"""
    # 项目内 assets（自包含，不依赖外部 data_collection）
    local_assets = Path(__file__).resolve().parents[3] / "tools" / "assets" / "g1"
    if (local_assets / "g1_body29_hand14.urdf").is_file():
        return local_assets / "g1_body29_hand14.urdf", local_assets
    # fallback: data_collection third_party
    root = Path(os.environ.get("DATA_COLLECTION_ROOT", Path.home() / "data_collection"))
    model_dir = root / "third_party" / "xr_teleoperate" / "assets" / "g1"
    urdf = model_dir / "g1_body29_hand14.urdf"
    return urdf, model_dir


def default_cache_path() -> Path:
    root = Path(os.environ.get("UNLOAD_ROOT", Path(__file__).resolve().parents[3]))
    root.mkdir(parents=True, exist_ok=True)
    return root / "log" / "g1d_model_cache.pkl"
