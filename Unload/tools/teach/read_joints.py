#!/usr/bin/env python3
"""只读读取 G1D 双臂 + Dex3 关节（不发任何运动指令）。

用途：像 TRON2 `read_joints.sh` 一样，摆好姿态后记下关节，做成原子动作
（home / via / pick / place / open / grasp …）写入 JSON，供后续 movej 回放。

用法：
  source ~/eagle/Unload/env.sh
  python tools/teach/read_joints.py --iface enxXXXX
  python tools/teach/read_joints.py --iface enxXXXX --once
  python tools/teach/read_joints.py --iface enxXXXX --teach          # 交互示教
  python tools/teach/read_joints.py --iface enxXXXX --save home     # 单次保存名
  bash tool/read_joints.sh --iface enxXXXX --teach

安全：仅订阅 rt/lowstate 与 rt/dex3/*/state，不写 cmd。
"""

from __future__ import annotations

import argparse
import json
import sys
import time
from datetime import datetime
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from src.robot.core.dds import init_dds
from src.robot.core.hand import (
    Dex3_1_Left_JointIndex,
    Dex3_1_Right_JointIndex,
    Dex3_Num_Motors,
)
from src.robot.core.joints import G1D_JointArmIndex, G1D_NUM_MOTORS

ARM_NAMES = [
    "left_shoulder_pitch",
    "left_shoulder_roll",
    "left_shoulder_yaw",
    "left_elbow",
    "left_wrist_roll",
    "left_wrist_pitch",
    "left_wrist_yaw",
    "right_shoulder_pitch",
    "right_shoulder_roll",
    "right_shoulder_yaw",
    "right_elbow",
    "right_wrist_roll",
    "right_wrist_pitch",
    "right_wrist_yaw",
]

DEX3_LEFT_NAMES = [
    "L_thumb0",
    "L_thumb1",
    "L_thumb2",
    "L_middle0",
    "L_middle1",
    "L_index0",
    "L_index1",
]

DEX3_RIGHT_NAMES = [
    "R_thumb0",
    "R_thumb1",
    "R_thumb2",
    "R_index0",
    "R_index1",
    "R_middle0",
    "R_middle1",
]

DEFAULT_POSES = ROOT / "tools" / "teach" / "unload_poses.json"


class JointReader:
    """只读 DDS 订阅。"""

    def __init__(self, iface: str | None, timeout_s: float = 5.0, no_hand: bool = False):
        from unitree_sdk2py.core.channel import ChannelSubscriber
        from unitree_sdk2py.idl.unitree_hg.msg.dds_ import HandState_, LowState_

        init_dds(iface)
        self.no_hand = no_hand
        self._arm_q = np.zeros(14)
        self._arm_dq = np.zeros(14)
        self._left_q = np.zeros(Dex3_Num_Motors)
        self._right_q = np.zeros(Dex3_Num_Motors)
        self._got_arm = False
        self._got_hand = False

        self._low = ChannelSubscriber("rt/lowstate", LowState_)
        self._low.Init()
        if not no_hand:
            self._hl = ChannelSubscriber("rt/dex3/left/state", HandState_)
            self._hl.Init()
            self._hr = ChannelSubscriber("rt/dex3/right/state", HandState_)
            self._hr.Init()

        t0 = time.time()
        while time.time() - t0 < timeout_s:
            self.poll()
            if self._got_arm and (no_hand or self._got_hand):
                break
            time.sleep(0.02)
        else:
            missing = []
            if not self._got_arm:
                missing.append("rt/lowstate")
            if not no_hand and not self._got_hand:
                missing.append("rt/dex3/*/state")
            raise TimeoutError(f"超时未收到: {', '.join(missing)}（检查网卡/上电/Dex3）")

    def poll(self) -> None:
        msg = self._low.Read()
        if msg is not None and len(msg.motor_state) >= G1D_NUM_MOTORS:
            self._arm_q = np.array(
                [msg.motor_state[i].q for i in G1D_JointArmIndex], dtype=float
            )
            self._arm_dq = np.array(
                [msg.motor_state[i].dq for i in G1D_JointArmIndex], dtype=float
            )
            self._got_arm = True

        if self.no_hand:
            return
        lm = self._hl.Read()
        rm = self._hr.Read()
        if lm is not None:
            for idx, jid in enumerate(Dex3_1_Left_JointIndex):
                self._left_q[idx] = lm.motor_state[jid].q
        if rm is not None:
            for idx, jid in enumerate(Dex3_1_Right_JointIndex):
                self._right_q[idx] = rm.motor_state[jid].q
        if lm is not None and rm is not None:
            self._got_hand = True

    def snapshot(self) -> dict:
        self.poll()
        out = {
            "timestamp": datetime.now().isoformat(timespec="seconds"),
            "arm_q": [round(float(x), 6) for x in self._arm_q],
            "arm_dq": [round(float(x), 6) for x in self._arm_dq],
            "arm_names": ARM_NAMES,
        }
        if not self.no_hand:
            out["dex3_left_q"] = [round(float(x), 6) for x in self._left_q]
            out["dex3_right_q"] = [round(float(x), 6) for x in self._right_q]
            out["dex3_left_names"] = DEX3_LEFT_NAMES
            out["dex3_right_names"] = DEX3_RIGHT_NAMES
        return out


def print_snapshot(snap: dict, verbose: bool = True) -> None:
    print("\n=== G1D arm (rad)  L5 + R5 ===")
    for i, name in enumerate(snap["arm_names"]):
        dq = snap["arm_dq"][i] if i < len(snap["arm_dq"]) else 0.0
        print(f"  [{i:2d}] {name:24s}  q={snap['arm_q'][i]:+.4f}  dq={dq:+.4f}")
    print(f"  arm_q = {snap['arm_q']}")

    if "dex3_left_q" in snap:
        print("\n=== Dex3 left (rad) ===")
        for i, name in enumerate(snap["dex3_left_names"]):
            print(f"  [{i}] {name:12s}  q={snap['dex3_left_q'][i]:+.4f}")
        print(f"  dex3_left_q  = {snap['dex3_left_q']}")
        print("\n=== Dex3 right (rad) ===")
        for i, name in enumerate(snap["dex3_right_names"]):
            print(f"  [{i}] {name:12s}  q={snap['dex3_right_q'][i]:+.4f}")
        print(f"  dex3_right_q = {snap['dex3_right_q']}")

    if verbose:
        print("\n# 可粘贴到 unload_poses.json 的片段:")
        frag = {"arm_q": snap["arm_q"]}
        if "dex3_right_q" in snap:
            frag["dex3_left_q"] = snap["dex3_left_q"]
            frag["dex3_right_q"] = snap["dex3_right_q"]
        print(json.dumps(frag, indent=2, ensure_ascii=False))


def save_pose(path: Path, name: str, snap: dict, note: str = "") -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    if path.is_file():
        data = json.loads(path.read_text())
    else:
        data = {
            "schema": "unload_g1d_poses_v1",
            "note": "G1D 原子动作示教点。arm_q=10 (L5+R5)；dex3_*=7。由 read_joints.py 写入。",
            "poses": {},
        }
    if "poses" not in data:
        data["poses"] = {}

    entry = {
        "arm_q": snap["arm_q"],
        "timestamp": snap["timestamp"],
    }
    if "dex3_left_q" in snap:
        entry["dex3_left_q"] = snap["dex3_left_q"]
        entry["dex3_right_q"] = snap["dex3_right_q"]
    if note:
        entry["note"] = note
    data["poses"][name] = entry
    data["updated"] = snap["timestamp"]
    path.write_text(json.dumps(data, indent=2, ensure_ascii=False) + "\n")
    print(f"[ok] 已写入 poses['{name}'] → {path}")


def teach_loop(reader: JointReader, poses_path: Path) -> int:
    print(
        "\n=== 示教模式（只读）===\n"
        "  1) 手动把机器人摆到目标姿态（开发模式/拖动或手掰）\n"
        "  2) 输入名字回车保存，例如: home / pick_via / place / open / grasp\n"
        "  3) 空行=只打印当前值；q / quit=退出\n"
        f"  保存文件: {poses_path}\n"
    )
    while True:
        try:
            line = input("pose name> ").strip()
        except (EOFError, KeyboardInterrupt):
            print()
            break
        if line.lower() in ("q", "quit", "exit"):
            break
        snap = reader.snapshot()
        print_snapshot(snap)
        if not line:
            continue
        note = ""
        if " " in line:
            # 允许: home 起始位
            name, note = line.split(None, 1)
        else:
            name = line
        save_pose(poses_path, name, snap, note=note)
    return 0


def main() -> int:
    ap = argparse.ArgumentParser(
        description="只读 G1D 臂+Dex3 关节，用于设计原子动作示教点"
    )
    ap.add_argument("--iface", default=None, help="DDS 网卡（或环境变量 UNLOAD_NETWORK_INTERFACE）")
    ap.add_argument("--once", action="store_true", help="读一次打印后退出（默认）")
    ap.add_argument("--loop", type=float, default=0.0, help="连续打印间隔秒；>0 则循环")
    ap.add_argument("--teach", action="store_true", help="交互示教：命名保存到 JSON")
    ap.add_argument("--save", default=None, help="读一次并保存为该 pose 名")
    ap.add_argument(
        "--poses",
        default=str(DEFAULT_POSES),
        help=f"示教 JSON 路径（默认 {DEFAULT_POSES}）",
    )
    ap.add_argument("--no-hand", action="store_true", help="只读臂，不订阅 Dex3")
    ap.add_argument("--timeout", type=float, default=5.0)
    ap.add_argument("--json", action="store_true", help="只输出一行 JSON（便于管道）")
    args = ap.parse_args()

    try:
        reader = JointReader(args.iface, timeout_s=args.timeout, no_hand=args.no_hand)
    except Exception as e:
        print(f"[error] {e}", file=sys.stderr)
        return 1

    poses_path = Path(args.poses)

    if args.teach:
        return teach_loop(reader, poses_path)

    if args.loop > 0:
        print(f"[info] 连续读取 interval={args.loop}s  Ctrl+C 退出")
        try:
            while True:
                snap = reader.snapshot()
                if args.json:
                    print(json.dumps(snap, ensure_ascii=False))
                else:
                    print_snapshot(snap, verbose=False)
                time.sleep(args.loop)
        except KeyboardInterrupt:
            print("\n[ok] stopped")
            return 0

    snap = reader.snapshot()
    if args.json:
        print(json.dumps(snap, ensure_ascii=False))
    else:
        print_snapshot(snap)
    if args.save:
        save_pose(poses_path, args.save, snap)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
