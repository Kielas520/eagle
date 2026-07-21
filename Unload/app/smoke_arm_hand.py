#!/usr/bin/env python3
"""臂 + Dex3 最小闭环 smoke。

默认 dry-run（不发 DDS）。仿真态用 --sim；真机必须 --yes。

  source ~/eagle/Unload/env.sh
  # IK 需要: conda activate lerobot

  python app/smoke_arm_hand.py
  python app/smoke_arm_hand.py --sim --viz   # 仿真 + MuJoCo 窗口
  python app/sim_ik_smoke.py --viz
  python app/smoke_arm_hand.py --yes --iface enxXXXX   # 真机，慎用
"""
from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

# 确保 Unload 根在路径中
ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from src.robot.interface import ArmController, HandController
from src.robot.core.log import info, set_verbose, warn
from src.viz.core import G1MujocoViz


def _mode(args) -> str:
    if args.yes:
        return "real"
    if args.sim:
        return "sim"
    return "dry_run"


def _create_arm(args, viz, home: list | None):
    """组装：选择 ArmController 实现。"""
    mode = _mode(args)
    if mode in ("sim", "dry_run"):
        from src.robot.core import G1Arm
        return G1Arm(mode=mode, home_q=home, enable_ik=not args.no_ik, viz=viz)
    else:
        from src.robot.core import G1Arm
        warn("=== REAL MODE：将向 rt/arm_sdk / Dex3 发指令，确认急停可用 ===")
        return G1Arm(mode="real", network_interface=args.iface, home_q=home,
                     enable_ik=not args.no_ik, viz=None)


def _create_hand(args):
    """组装：选择 HandController 实现。"""
    mode = _mode(args)
    if mode in ("sim", "dry_run"):
        from src.robot.test.mock import MockHand
        return MockHand(hand="right")
    else:
        from src.robot.core import Dex3Hand
        return Dex3Hand(mode="real", network_interface=args.iface, hand="right")


def run_smoke(
    arm: ArmController,
    hand: HandController | None,
    *,
    poses_json: str | Path = "",
    home_q: list | None = None,
    raise_q: list | None = None,
    duration_s: float = 0.0,
    hold_s: float = 0.0,
    viz: bool = False,
    action_names: list | None = None,
    action_tcpposes: dict | None = None,
):
    """执行 smoke 流程（纯逻辑，不依赖 CLI）。"""
    import time
    home = home_q
    raise_right = raise_q
    if poses_json:
        poses = json.loads(Path(poses_json).read_text())
        # 兼容两种格式
        home = home or poses.get("home_q")
        if not home and "poses" in poses and "home" in poses["poses"]:
            home = poses["poses"]["home"]["arm_q"]
        raise_right = raise_right or poses.get("raise_right_q")
        if not raise_right and "poses" in poses and "raise_right" in poses["poses"]:
            raise_right = poses["poses"]["raise_right"]["arm_q"]
        if not raise_right:
            raise_right = home  # fallback

    dur = duration_s if duration_s > 0 else 1.5

    info("=== 1) go_home ===")
    arm.go_home(duration_s=dur, home_q=home)

    if hand is not None:
        info("=== 2) dex3 open ===")
        hand.open()
        if hasattr(arm, '_viz') and arm._viz is not None:
            lq, rq = hand.get_state()
            arm._viz.set_hand_q(lq, rq)

    info("=== 3) movej raise_right ===")
    arm.movej(raise_right, duration_s=dur)

    if hand is not None:
        info("=== 4) dex3 grasp / release ===")
        hand.grasp_box()
        if hasattr(arm, '_viz') and arm._viz is not None:
            arm._viz.set_hand_q(*hand.get_state())
        hand.release()
        if hasattr(arm, '_viz') and arm._viz is not None:
            arm._viz.set_hand_q(*hand.get_state())

    # 小幅度 movep（右臂 X 前伸 ~3cm），验证 IK 链路
    fk = arm.fk()
    if fk is not None:
        info("=== 5) movep 右臂小前伸 ===")
        r = fk["right"]["xyz"].copy()
        r[0] += 0.03
        ok = arm.movep(right_xyz=r, duration_s=dur)
        if not ok:
            warn("movep 失败（可调 workspace / 目标）")
    else:
        info("=== 5) skip movep（无 IK）===")

    # ── 自定义动作序列 ──
    if action_names and poses_json:
        poses = json.loads(Path(poses_json).read_text())
        pose_dict = poses.get("poses", poses)  # 兼容嵌套和平铺
        for i, name in enumerate(action_names):
            info(f"=== 6+{i}) action: {name} ===")
            # 优先 TCP（带朝向），其次 arm_q
            tcp = action_tcpposes.get(name, {}) if action_tcpposes else {}
            tcp_xyz = tcp.get("tcp_xyz")
            tcp_quat = tcp.get("tcp_right_quat_xyzw")
            arm_q = None
            entry = pose_dict.get(name, {})
            if isinstance(entry, dict):
                arm_q = entry.get("arm_q")
            elif isinstance(entry, list):
                arm_q = entry

            if tcp_xyz and hasattr(arm, "_ik") and arm._ik is not None:
                info(f"  tcp→movep xyz={[round(x,3) for x in tcp_xyz]}")
                arm.movep(right_xyz=tcp_xyz, right_quat_xyzw=tcp_quat, duration_s=dur)
            elif arm_q:
                info(f"  arm_q→movej")
                arm.movej(arm_q, duration_s=dur)
            else:
                warn(f"  {name}: 无 arm_q 也无 tcp_xyz，跳过")
            time.sleep(hold_s)

    info(f"=== {6+len(action_names) if action_names else 6}) go_home ===")
    arm.go_home(duration_s=dur, home_q=home)
    if hand is not None:
        hand.open()
    info("=== DONE ===")

    if viz and hold_s > 0:
        info(f"[mujoco] 停留 {hold_s:.0f}s…")
        time.sleep(hold_s)


def main() -> int:
    ap = argparse.ArgumentParser(description="Unload G1 arm + Dex3 smoke")
    ap.add_argument("--yes", action="store_true", help="真机发 DDS（危险）")
    ap.add_argument("--sim", action="store_true", help="仿真内存状态（不发 DDS）")
    ap.add_argument("--viz", action="store_true", help="MuJoCo 窗口看姿态（建议与 --sim 同开）")
    ap.add_argument("--hold", type=float, default=1.5, help="结束后可视化停留秒数")
    ap.add_argument("--iface", default=None, help="DDS 网卡，或环境变量 UNLOAD_NETWORK_INTERFACE")
    ap.add_argument("--poses", default=str(ROOT / "tools" / "teach" / "unload_poses.json"))
    ap.add_argument("--no-hand", action="store_true", help="只测臂")
    ap.add_argument("--no-ik", action="store_true", help="跳过 Pinocchio（仅 movej）")
    ap.add_argument("--action", default=None, help="依次经过的位姿名，逗号分隔（如 home,table）")
    ap.add_argument("--tcp", action="store_true", help="位姿文件是 TCP 格式（unload_tcps.json）")
    ap.add_argument("--verbose", action="store_true")
    args = ap.parse_args()
    set_verbose(args.verbose)

    mode = _mode(args)
    home = None
    poses_path = Path(args.poses)
    if poses_path.is_file():
        poses = json.loads(poses_path.read_text())
        # 兼容 unload_poses.json（嵌套格式）和 poses_home.json（平铺格式）
        if "home_q" in poses:
            home = poses["home_q"]
        elif "poses" in poses and "home" in poses["poses"]:
            home = poses["poses"]["home"]["arm_q"]

    want_viz = bool(args.viz) and mode != "real"
    viz = G1MujocoViz(show=True) if want_viz else None
    arm = _create_arm(args, viz, home)
    hand = None if args.no_hand else _create_hand(args)

    # 计算执行时长
    if mode in ("sim", "real"):
        dur = 1.5
    elif viz:
        dur = 1.5
    else:
        dur = 0.0  # dry-run 无 viz：不做插值

    # 解析 action 列表
    action_names = None
    action_tcpposes = {}
    if args.action:
        action_names = [n.strip() for n in args.action.split(",")]
        if args.tcp:
            from tools.teach.read_tcp import load_poses as _load_tcp
            action_tcpposes = _load_tcp(poses_path) if poses_path.is_file() else {}

    try:
        run_smoke(
            arm,
            hand,
            poses_json=args.poses,
            home_q=home,
            duration_s=dur,
            hold_s=float(args.hold),
            viz=viz,
            action_names=action_names,
            action_tcpposes=action_tcpposes,
        )
        return 0
    finally:
        arm.close()
        if hand is not None:
            hand.close()


if __name__ == "__main__":
    raise SystemExit(main())
