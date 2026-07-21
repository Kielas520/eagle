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


def load_poses(path: Path) -> dict[str, dict]:
    """返回 {name: {"arm_q": [...], "left_q": [...]|None, "right_q": [...]|None}}"""
    data = json.loads(path.read_text())

    # 格式 1: poses_home.json
    if "home_q" in data and isinstance(data["home_q"], list):
        return {
            "home": {"arm_q": data["home_q"], "left_q": None, "right_q": None},
            "raise_right": {"arm_q": data.get("raise_right_q", data["home_q"]),
                            "left_q": None, "right_q": None},
        }

    # 格式 2: unload_poses.json
    if "poses" in data:
        return {
            name: {
                "arm_q": entry["arm_q"],
                "left_q": entry.get("dex3_left_q"),
                "right_q": entry.get("dex3_right_q"),
            }
            for name, entry in data["poses"].items()
        }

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

    arm = G1Arm(mode="sim", enable_ik=True, visualize=True)
    if arm._viz is None:
        warn("MuJoCo 窗口未打开，检查 DISPLAY / mujoco")
        arm.close()
        return 1

    try:
        for name, p in poses.items():
            q = p["arm_q"]
            info(f"\n=== 展示: {name} ===")
            info(f"  arm_q: {[round(float(x), 3) for x in q]}")
            arm.movej(q, duration_s=1.5)
            # 手部动作
            if p["left_q"] is not None and p["right_q"] is not None:
                arm._viz.set_hand_q(p["left_q"], p["right_q"])
                info(f"  手: L={[round(float(x),2) for x in p['left_q']]} R={[round(float(x),2) for x in p['right_q']]}")
            # TCP 坐标轴
            fk = arm.fk()
            if fk:
                arm._viz.draw_tcp_axes(fk["right"]["xyz"], fk["right"]["T"])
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
