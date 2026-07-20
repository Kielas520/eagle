#!/usr/bin/env python3
"""臂 + Dex3 最小闭环 smoke。

默认 dry-run（不发 DDS）。仿真态用 --sim；真机必须 --yes。

  source ~/eagle/Unload/env.sh
  # IK 需要: conda activate lerobot

  python run/smoke_arm_hand.py
  python run/smoke_arm_hand.py --sim --viz   # 仿真 + MuJoCo 窗口
  python run/sim_ik_smoke.py --viz
  python run/smoke_arm_hand.py --yes --iface enxXXXX   # 真机，慎用
"""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from lib import unload_log as log
from lib.dex3_hand import Dex3Hand
from lib.g1_arm import G1Arm


def _mode(args) -> str:
    if args.yes:
        return "real"
    if args.sim:
        return "sim"
    return "dry_run"


def main() -> int:
    ap = argparse.ArgumentParser(description="Unload G1 arm + Dex3 smoke")
    ap.add_argument("--yes", action="store_true", help="真机发 DDS（危险）")
    ap.add_argument("--sim", action="store_true", help="仿真内存状态（不发 DDS）")
    ap.add_argument("--viz", action="store_true", help="MuJoCo 窗口看姿态（建议与 --sim 同开）")
    ap.add_argument("--hold", type=float, default=1.5, help="结束后可视化停留秒数")
    ap.add_argument("--iface", default=None, help="DDS 网卡，或环境变量 UNLOAD_NETWORK_INTERFACE")
    ap.add_argument("--poses", default=str(ROOT / "tool" / "poses_home.json"))
    ap.add_argument("--no-hand", action="store_true", help="只测臂")
    ap.add_argument("--no-ik", action="store_true", help="跳过 Pinocchio（仅 movej）")
    ap.add_argument("--verbose", action="store_true")
    args = ap.parse_args()
    log.set_verbose(args.verbose)

    mode = _mode(args)
    if mode == "real":
        log.warn("=== REAL MODE：将向 rt/arm_sdk / Dex3 发指令，确认急停可用 ===")

    poses = json.loads(Path(args.poses).read_text())
    home = poses.get("home_q")
    raise_q = poses.get("raise_right_q", home)

    viz = bool(args.viz) and mode != "real"
    arm = G1Arm(
        mode=mode,
        network_interface=args.iface,
        home_q=home,
        enable_ik=not args.no_ik,
        visualize=viz,
    )
    hand = None
    if not args.no_hand:
        hand = Dex3Hand(mode=mode, network_interface=args.iface, hand="right")

    def dur(s: float) -> float:
        if mode in ("sim", "real"):
            return s
        return s if viz else 0.0

    try:
        log.info("=== 1) go_home ===")
        arm.go_home(duration_s=dur(1.5), home_q=home)

        if hand is not None:
            log.info("=== 2) dex3 open ===")
            hand.open()
            if arm._viz is not None:
                lq, rq = hand.get_state()
                arm._viz.set_hand_q(lq, rq)

        log.info("=== 3) movej raise_right ===")
        arm.movej(raise_q, duration_s=dur(2.0))

        if hand is not None:
            log.info("=== 4) dex3 grasp / release ===")
            hand.grasp_box()
            if arm._viz is not None:
                arm._viz.set_hand_q(*hand.get_state())
            hand.release()
            if arm._viz is not None:
                arm._viz.set_hand_q(*hand.get_state())

        # 小幅度 movep（右臂 X 前伸 ~3cm），验证 IK 链路
        if arm._ik is not None:
            log.info("=== 5) movep 右臂小前伸 ===")
            fk = arm.fk()
            r = fk["right"]["xyz"].copy()
            r[0] += 0.03
            ok = arm.movep(right_xyz=r, duration_s=dur(2.0))
            if not ok:
                log.warn("movep 失败（可调 workspace / 目标）")
        else:
            log.info("=== 5) skip movep（无 IK）===")

        log.info("=== 6) go_home ===")
        arm.go_home(duration_s=dur(1.5), home_q=home)
        log.info("=== DONE ===")
        if viz and args.hold > 0:
            import time

            log.info(f"[mujoco] 停留 {args.hold:.0f}s…")
            time.sleep(args.hold)
        return 0
    finally:
        arm.close()
        if hand is not None:
            hand.close()


if __name__ == "__main__":
    raise SystemExit(main())
