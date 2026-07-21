#!/usr/bin/env python3
"""只读 G1D 双臂 TCP 位姿（纯订阅，不写 cmd）。

用法:
  source ~/eagle/Unload/env.sh
  python tools/teach/read_tcp.py --yes --once
  python tools/teach/read_tcp.py --yes --save my_pose
  python tools/teach/read_tcp.py --yes --teach

安全: 仅订阅 rt/lowstate，不发布任何指令。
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
from src.robot.core.joints import DEFAULT_HOME_Q, G1D_ARM_DOF, G1D_JointArmIndex, G1D_NUM_MOTORS


def _mat_to_quat(R):
    """3x3 旋转矩阵 → xyzw 四元数。"""
    import pinocchio as pin
    q = pin.Quaternion(R)
    return (q.x, q.y, q.z, q.w)

DEFAULT_TCPS = ROOT / "tools" / "teach" / "unload_tcps.json"


class TCPReader:
    """只读 DDS 订阅，FK 算 TCP。不创建任何 Publisher。"""

    def __init__(self, iface: str | None, timeout_s: float = 5.0):
        from unitree_sdk2py.core.channel import ChannelSubscriber
        from unitree_sdk2py.idl.unitree_hg.msg.dds_ import LowState_

        init_dds(iface)
        self._arm_q = np.zeros(G1D_ARM_DOF)
        self._got = False

        self._sub = ChannelSubscriber("rt/lowstate", LowState_)
        self._sub.Init()
        t0 = time.time()
        while time.time() - t0 < timeout_s:
            self.poll()
            if self._got:
                break
            time.sleep(0.02)
        else:
            raise TimeoutError("超时未收到 rt/lowstate（检查网卡/上电）")

        self._ik = None
        try:
            from src.ik.core.g1_ik import G1ArmIK
            self._ik = G1ArmIK()
        except Exception as e:
            print(f"[warn] IK/FK 不可用: {e}", file=sys.stderr)

    def poll(self) -> None:
        msg = self._sub.Read()
        if msg is not None and len(msg.motor_state) >= G1D_NUM_MOTORS:
            self._arm_q = np.array([msg.motor_state[i].q for i in G1D_JointArmIndex], dtype=float)
            self._got = True

    def snapshot(self) -> dict:
        self.poll()
        out: dict = {
            "timestamp": datetime.now().isoformat(timespec="seconds"),
            "arm_q": [round(float(x), 6) for x in self._arm_q],
        }
        if self._ik is not None:
            fk = self._ik.fk(self._arm_q)
            if "left" in fk:
                out["tcp_left_xyz"] = [round(float(x), 6) for x in fk["left"]["xyz"]]
                q = _mat_to_quat(fk["left"]["T"][:3, :3])
                out["tcp_left_quat_xyzw"] = [round(float(x), 6) for x in q]
            if "right" in fk:
                out["tcp_right_xyz"] = [round(float(x), 6) for x in fk["right"]["xyz"]]
                q = _mat_to_quat(fk["right"]["T"][:3, :3])
                out["tcp_right_quat_xyzw"] = [round(float(x), 6) for x in q]
        return out


def print_snapshot(snap: dict) -> None:
    print(f"\n=== TCP @ {snap.get('timestamp', '?')} ===")
    print(f"  arm_q (14): {snap.get('arm_q', [])}")
    if "tcp_left_xyz" in snap:
        print(f"  left  xyz:  {snap['tcp_left_xyz']}")
    if "tcp_right_xyz" in snap:
        print(f"  right xyz:  {snap['tcp_right_xyz']}")


def save_tcp(path: Path, name: str, snap: dict, note: str = "") -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    if path.is_file():
        data = json.loads(path.read_text())
    else:
        data = {
            "schema": "unload_g1d_tcps_v1",
            "note": "G1D TCP 位姿记录。tcp_*_xyz=基座系坐标(m)。由 read_tcp.py 写入。",
            "poses": {},
        }
    data.setdefault("poses", {})
    entry = {"timestamp": snap["timestamp"]}
    if "tcp_left_xyz" in snap:
        entry["tcp_left_xyz"] = snap["tcp_left_xyz"]
    if "tcp_left_quat_xyzw" in snap:
        entry["tcp_left_quat_xyzw"] = snap["tcp_left_quat_xyzw"]
    if "tcp_right_xyz" in snap:
        entry["tcp_right_xyz"] = snap["tcp_right_xyz"]
    if "tcp_right_quat_xyzw" in snap:
        entry["tcp_right_quat_xyzw"] = snap["tcp_right_quat_xyzw"]
    if note:
        entry["note"] = note
    data["poses"][name] = entry
    data["updated"] = snap["timestamp"]
    path.write_text(json.dumps(data, indent=2, ensure_ascii=False) + "\n")
    print(f"[ok] 已写入 poses['{name}'] → {path}")


def teach_loop(reader: TCPReader, path: Path) -> int:
    print(
        "\n=== 示教模式（只读）===\n"
        "  1) 把机器人摆到目标姿态\n"
        "  2) 输入名字回车保存，例如: home / pick / place\n"
        "  3) 空行=只打印当前值；q=退出\n"
        f"  保存文件: {path}\n"
    )
    while True:
        try:
            line = input("tcp name> ").strip()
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
            name, note = line.split(None, 1)
        else:
            name = line
        save_tcp(path, name, snap, note=note)
    return 0


def main() -> int:
    ap = argparse.ArgumentParser(description="只读 G1D TCP 位姿（纯订阅）")
    ap.add_argument("--iface", default=None, help="DDS 网卡")
    ap.add_argument("--yes", action="store_true", help="连真机读（纯订阅，不发指令）")
    ap.add_argument("--once", action="store_true", help="读一次打印后退出")
    ap.add_argument("--loop", type=float, default=0.0, help="连续打印间隔秒")
    ap.add_argument("--teach", action="store_true", help="交互示教：命名保存")
    ap.add_argument("--save", default=None, help="读一次并保存为该名字")
    ap.add_argument("--note", default="", help="保存时的备注")
    ap.add_argument("--tcps", default=str(DEFAULT_TCPS), help=f"TCP JSON 路径（默认 {DEFAULT_TCPS}）")
    ap.add_argument("--json", action="store_true", help="只输出一行 JSON")
    ap.add_argument("--timeout", type=float, default=5.0)
    args = ap.parse_args()

    if args.yes:
        try:
            reader = TCPReader(args.iface, timeout_s=args.timeout)
        except Exception as e:
            print(f"[error] {e}", file=sys.stderr)
            return 1
    else:
        # 干跑：用默认 home 位姿
        reader = None
        arm_q = np.array(DEFAULT_HOME_Q, dtype=float)
        snap = {"timestamp": datetime.now().isoformat(timespec="seconds"),
                "arm_q": [round(float(x), 6) for x in arm_q]}
        try:
            from src.ik.core.g1_ik import G1ArmIK
            ik = G1ArmIK()
            fk = ik.fk(arm_q)
            snap["tcp_left_xyz"] = [round(float(x), 6) for x in fk["left"]["xyz"]]
            snap["tcp_right_xyz"] = [round(float(x), 6) for x in fk["right"]["xyz"]]
        except Exception as e:
            print(f"[warn] FK 不可用: {e}", file=sys.stderr)

        if args.teach:
            print("[info] dry_run 模式不支持 --teach，请加 --yes 连真机")
            return 1
        if args.json:
            print(json.dumps(snap, ensure_ascii=False))
        else:
            print_snapshot(snap)
        if args.save:
            save_tcp(Path(args.tcps), args.save, snap, note=args.note)
        return 0

    # --yes 模式
    tcps_path = Path(args.tcps)

    if args.teach:
        return teach_loop(reader, tcps_path)

    if args.loop > 0:
        print(f"[info] 连续读取 interval={args.loop}s  Ctrl+C 退出")
        try:
            while True:
                snap = reader.snapshot()
                if args.json:
                    print(json.dumps(snap, ensure_ascii=False))
                else:
                    print_snapshot(snap)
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
        save_tcp(tcps_path, args.save, snap, note=args.note)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
