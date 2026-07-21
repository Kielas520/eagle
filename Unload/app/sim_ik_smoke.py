#!/usr/bin/env python3
"""纯仿真：Pinocchio IK + movej/movep，可选 MuJoCo 窗口（对齐 TRON2 用 RViz 看姿态）。

  conda activate lerobot
  source ~/eagle/Unload/env.sh
  python app/sim_ik_smoke.py --viz          # 开 MuJoCo 看臂动
  python app/sim_ik_smoke.py --viz --hold 5 # 结束后窗口多留几秒
"""
from __future__ import annotations

import argparse
import sys
import time
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from src.robot.core.log import error, info, set_verbose, warn
from src.robot.core import G1Arm
from src.viz.core import G1MujocoViz


def main() -> int:
    ap = argparse.ArgumentParser(description="G1 IK/MoveP sim smoke（可选 MuJoCo 可视化）")
    ap.add_argument("--dry-run", action="store_true", help="dry_run 模式（加 --viz 仍可看动画）")
    ap.add_argument("--viz", action="store_true", help="打开 MuJoCo 窗口看机器人姿态")
    ap.add_argument("--no-viz", action="store_true", help="强制不开窗口")
    ap.add_argument("--hold", type=float, default=2.0, help="结束后窗口停留秒数")
    ap.add_argument("--delta-x", type=float, default=0.05, help="右臂前伸量 (m)")
    ap.add_argument("--verbose", action="store_true")
    args = ap.parse_args()
    set_verbose(args.verbose)

    mode = "dry_run" if args.dry_run else "sim"
    want_viz = bool(args.viz) and not args.no_viz
    viz = G1MujocoViz(show=True) if want_viz else None
    arm = G1Arm(mode=mode, enable_ik=True, viz=viz)
    if arm._ik is None:
        error("Pinocchio IK 未加载。请: conda activate lerobot && source env.sh")
        return 1
    if want_viz and viz is None:
        warn("请求了 --viz 但窗口未打开（检查 DISPLAY / mujoco）")

    fk0 = arm.fk()
    info(f"FK home L={np.round(fk0['left']['xyz'], 3)} R={np.round(fk0['right']['xyz'], 3)}")

    arm.go_home(duration_s=1.0)
    target = fk0["right"]["xyz"].copy()
    target[0] += args.delta_x
    info(f"目标右臂 xyz={np.round(target, 3).tolist()}")
    ok = arm.movep(right_xyz=target, duration_s=2.0)
    fk1 = arm.fk()
    info(f"FK after L={np.round(fk1['left']['xyz'], 3)} R={np.round(fk1['right']['xyz'], 3)}")
    arm.go_home(duration_s=1.0)

    if viz and args.hold > 0:
        info(f"[mujoco] 停留 {args.hold:.0f}s（可拖动视角）…")
        time.sleep(args.hold)
    arm.close()
    return 0 if ok else 2


if __name__ == "__main__":
    raise SystemExit(main())
