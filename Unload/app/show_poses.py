#!/usr/bin/env python3
"""可视化示教点位：读 JSON → sim+MuJoCo 逐点展示。

用法:
  source env.sh
  python app/show_poses.py --poses tools/teach/unload_poses.json
  python app/show_poses.py --poses tools/teach/poses_home.json --hold 3
"""
from __future__ import annotations

import argparse
import json
import sys
import time
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from src.robot.core import G1Arm
from src.robot.core.log import info, warn, set_verbose


def load_poses(path: Path) -> dict[str, list]:
    """兼容两种 JSON 格式：poses_home.json（顶层 home_q）和 unload_poses.json（嵌套 poses）。"""
    data = json.loads(path.read_text())

    # 格式 1: poses_home.json — {"home_q": [...], "raise_right_q": [...]}
    if "home_q" in data and isinstance(data["home_q"], list):
        return {"home": data["home_q"], "raise_right": data.get("raise_right_q", data["home_q"])}

    # 格式 2: unload_poses.json — {"poses": {"home": {"arm_q": [...]}, ...}}
    if "poses" in data:
        return {name: entry["arm_q"] for name, entry in data["poses"].items()}

    raise ValueError(f"无法识别 JSON 格式: {path}")


def main() -> int:
    ap = argparse.ArgumentParser(description="可视化示教点位（sim + MuJoCo）")
    ap.add_argument("--poses", required=True, help="JSON 位姿文件路径")
    ap.add_argument("--hold", type=float, default=2.0, help="每点停留秒数")
    ap.add_argument("--verbose", action="store_true")
    args = ap.parse_args()
    set_verbose(args.verbose)

    poses_path = Path(args.poses)
    if not poses_path.is_file():
        warn(f"文件不存在: {poses_path}")
        return 1

    poses = load_poses(poses_path)
    info(f"加载 {len(poses)} 个位姿: {list(poses.keys())}")

    arm = G1Arm(mode="sim", enable_ik=False, visualize=True)
    if arm._viz is None:
        warn("MuJoCo 窗口未打开，检查 DISPLAY / mujoco")
        arm.close()
        return 1

    try:
        for name, q in poses.items():
            info(f"\n=== 展示: {name} ===")
            info(f"  arm_q: {[round(float(x), 3) for x in q]}")
            arm.movej(q, duration_s=1.5)
            time.sleep(args.hold)

        info("\n=== 回 home ===")
        arm.go_home(duration_s=1.5)
        time.sleep(args.hold)

        info("=== DONE ===")
        return 0
    finally:
        arm.close()


if __name__ == "__main__":
    raise SystemExit(main())
