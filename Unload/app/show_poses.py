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
    """返回 {name: {"arm_q": [...]|None, "tcp_xyz": [...]|None, "left_q": ..., "right_q": ...}}"""
    data = json.loads(path.read_text())

    # 格式 1: poses_home.json
    if "home_q" in data and isinstance(data["home_q"], list):
        return {
            "home": {"tcp_xyz": None, "arm_q": data["home_q"], "left_q": None, "right_q": None},
            "raise_right": {"tcp_xyz": None, "arm_q": data.get("raise_right_q", data["home_q"]),
                            "left_q": None, "right_q": None},
        }

    # 格式 2: unload_poses.json / unload_tcps.json
    if "poses" in data:
        out = {}
        for name, entry in data["poses"].items():
            has_tcp = "tcp_right_xyz" in entry
            out[name] = {
                "tcp_xyz": entry.get("tcp_right_xyz") if has_tcp else None,
                "tcp_right_quat_xyzw": entry.get("tcp_right_quat_xyzw"),
                "arm_q": entry.get("arm_q"),
                "left_q": entry.get("dex3_left_q") if "dex3_left_q" in entry else None,
                "right_q": entry.get("dex3_right_q") if "dex3_right_q" in entry else None,
            }
        return out

    raise ValueError(f"无法识别 JSON 格式: {path}")


def main() -> int:
    ap = argparse.ArgumentParser(description="可视化示教点位（sim + MuJoCo）")
    ap.add_argument("--poses", default=None, help="JSON 位姿文件路径（不给则显示默认 home）")
    ap.add_argument("--hold", type=float, default=3.0, help="每点停留秒数")
    ap.add_argument("--verbose", action="store_true")
    args = ap.parse_args()
    set_verbose(args.verbose)

    arm = G1Arm(mode="sim", enable_ik=True, visualize=True)
    if arm._viz is None:
        warn("MuJoCo 窗口未打开")
        arm.close()
        return 1

    try:
        if args.poses:
            poses_path = Path(args.poses)
            if not poses_path.is_file():
                warn(f"文件不存在: {poses_path}")
                return 1
            poses = load_poses(poses_path)
            info(f"加载 {len(poses)} 个位姿: {list(poses.keys())}")

            for name, p in poses.items():
                info(f"\n=== 展示: {name} ===")
                tcp = p.get("tcp_xyz")
                quat = p.get("tcp_right_quat_xyzw")
                if tcp and arm._ik is not None:
                    info(f"  tcp_xyz: {tcp}  → 先回 home 再 movep IK")
                    arm.go_home(duration_s=1.0)
                    arm.movep(right_xyz=tcp, right_quat_xyzw=quat, duration_s=2.0)
                elif p.get("arm_q"):
                    q = p["arm_q"]
                    info(f"  arm_q: {[round(float(x), 3) for x in q]}")
                    arm.movej(q, duration_s=1.5)
                else:
                    warn(f"  {name}: 无 arm_q 也无 tcp_xyz，跳过")
                    continue
                if p.get("left_q") is not None and p.get("right_q") is not None:
                    arm._viz.set_hand_q(p["left_q"], p["right_q"])
                fk = arm.fk()
                if fk:
                    arm._viz.draw_tcp_axes(fk["right"]["xyz"], fk["right"]["T"])
                time.sleep(args.hold)

            info("\n=== 回 home ===")
            arm.go_home(duration_s=1.5)
            time.sleep(args.hold)
            info("=== DONE ===")
        else:
            info("默认 home 姿态，观察 TCP 坐标轴（Ctrl+C 退出）")
            arm.go_home(duration_s=1.5)
            fk = arm.fk()
            if fk:
                arm._viz.draw_tcp_axes(fk["right"]["xyz"], fk["right"]["T"])
                left_fk = fk["left"]
                arm._viz.draw_tcp_axes(left_fk["xyz"], left_fk["T"])
            # 一直停住直到窗口关闭
            while arm._viz.is_open:
                time.sleep(0.1)
        return 0
    finally:
        arm.close()


if __name__ == "__main__":
    raise SystemExit(main())
