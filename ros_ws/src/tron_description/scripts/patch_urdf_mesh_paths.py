#!/usr/bin/env python3
"""构建时把 tron2_sim.urdf 中 mesh 路径统一为 package://tron_description/meshes/。"""
from __future__ import annotations

from pathlib import Path

OLD = "package://robot_description/tron2/DACH_TRON2A/meshes/"
NEW = "package://tron_description/meshes/"


def main() -> None:
    urdf = Path(__file__).resolve().parents[1] / "urdf" / "tron2_sim.urdf"
    text = urdf.read_text(encoding="utf-8")
    if OLD not in text:
        return
    urdf.write_text(text.replace(OLD, NEW), encoding="utf-8")
    print(f"patched mesh paths in {urdf}")


if __name__ == "__main__":
    main()
