#!/usr/bin/env python3
"""读取 G1D 双臂 TCP（L_ee / R_ee @ pelvis），对齐 TRON2 read_tcp 流程。

定义（非 Unitree 官方 link）：
  base = pelvis
  TCP  = L_ee / R_ee = wrist_roll 局部 +X 0.20 m（Pinocchio OP 帧）

默认只读关节 + FK，不发运动指令。
  --yes：连真机 lowstate 读当前臂角再 FK
  不加 --yes：用 --q-from-poses / 默认 home 姿态做 FK（纯仿真）

用法：
  bash tool/read_tcp.sh
  bash tool/read_tcp.sh --q-from-poses home
  bash tool/read_tcp.sh --yes                    # 真机读关节 → TCP
  bash tool/read_tcp.sh --save /tmp/tcp.json
  bash tool/read_tcp.sh --arm right --save /tmp/tcp_r.json
"""

from __future__ import annotations

import argparse
import json
import sys
from datetime import datetime
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from src.robot.core import G1Arm

BASE_FRAME = "pelvis"
DEFAULT_EE_OFFSET_M = 0.20
LEFT_EE_FRAME = "L_ee"
RIGHT_EE_FRAME = "R_ee"

DEFAULT_POSES = ROOT / "tools" / "teach" / "unload_poses.json"


def _print_side(name: str, entry: dict) -> None:
    xyz = entry.get("xyz", [0, 0, 0])
    print(f"=== {name} TCP ({entry.get('frame', '?')} @ {BASE_FRAME}) ===")
    print(f"  position xyz (m):  [{xyz[0]:+.6f}, {xyz[1]:+.6f}, {xyz[2]:+.6f}]")


def main() -> int:
    ap = argparse.ArgumentParser(description="Read G1D TCP (L_ee/R_ee @ pelvis)")
    ap.add_argument("--yes", action="store_true", help="真机读 lowstate 关节再 FK（只读，不运动）")
    ap.add_argument("--iface", default=None)
    ap.add_argument("--arm", choices=("left", "right", "both"), default="both")
    ap.add_argument("--save", metavar="PATH", help="保存 JSON（可供 movep --from-json）")
    ap.add_argument("--q-from-poses", default=None, metavar="NAME")
    ap.add_argument("--poses", default=str(DEFAULT_POSES))
    args = ap.parse_args()

    mode = "real" if args.yes else "dry_run"
    home_q = None
    if args.q_from_poses:
        data = json.loads(Path(args.poses).read_text())
        home_q = data["poses"][args.q_from_poses]["arm_q"]

    arm = G1Arm(
        mode=mode,
        network_interface=args.iface,
        home_q=home_q,
        enable_ik=True,
        visualize=False,
    )
    try:
        fk = arm.fk()
        arm_q = arm.get_q()
    finally:
        arm.close()

    print(f"base={BASE_FRAME}  ee_offset_m={DEFAULT_EE_OFFSET_M}m  mode={mode}")
    if args.arm in ("left", "both") and fk and "left" in fk:
        _print_side("left", fk["left"])
    if args.arm in ("right", "both") and fk and "right" in fk:
        _print_side("right", fk["right"])

    if args.save:
        out = {
            "schema": "unload_g1d_tcp_v1",
            "note": f"{LEFT_EE_FRAME}/{RIGHT_EE_FRAME} @ {BASE_FRAME}; offset_x={DEFAULT_EE_OFFSET_M}m",
            "timestamp": datetime.now().isoformat(timespec="seconds"),
            "base": BASE_FRAME,
            "ee_offset_m": DEFAULT_EE_OFFSET_M,
            "arm_q": [round(float(x), 6) for x in arm_q],
            "left": {
                "xyz": [round(float(x), 6) for x in fk["left"]["xyz"]],
                "frame": LEFT_EE_FRAME,
            } if fk and "left" in fk else None,
            "right": {
                "xyz": [round(float(x), 6) for x in fk["right"]["xyz"]],
                "frame": RIGHT_EE_FRAME,
            } if fk and "right" in fk else None,
        }
        path = Path(args.save)
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(json.dumps(out, indent=2, ensure_ascii=False) + "\n")
        print(f"[ok] saved {path}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
