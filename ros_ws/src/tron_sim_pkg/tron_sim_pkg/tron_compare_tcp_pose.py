#!/usr/bin/env python3
"""对比 TRON2 两种 TCP 来源（同一 WebSocket 连接内连续采样）。

1. FK：request_get_joint_state → URDF FK → grasper_base_* @ base_Link
2. SDK：request_get_move_pose → 机内双臂末端（文档 3.6.6，与 MoveP 同系）

用法：
    bash ~/eagle/Embodied/tool/compare_tcp_pose.sh
    bash ~/eagle/Embodied/tool/compare_tcp_pose.sh --arm right --loop --interval 2
    python -m tron_sim_pkg.tron_compare_tcp_pose --once
"""

from __future__ import annotations

import argparse
import time
from pathlib import Path

import numpy as np
import yaml
from ament_index_python.packages import get_package_share_directory

from tron_sim_pkg.tron_ws_joints import (
    fetch_tcp_compare_snapshot_ws,
    quat_angle_deg,
    sdk_arrays_to_xyzw_quat,
)
from tron_sim_pkg.urdf_arm_chain import UrdfArmChain, matrix_to_pose


def _load_cfg() -> dict:
    desc_share = get_package_share_directory("tron_description")
    with open(Path(desc_share) / "config" / "joint_names.yaml", encoding="utf-8") as f:
        return yaml.safe_load(f)


def _pose_from_matrix(T: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    pos, quat = matrix_to_pose(T)
    return np.asarray(pos, dtype=float), np.asarray(quat, dtype=float)


def _fk_pose(joint_map: dict[str, float], cfg: dict, arm: str) -> tuple[np.ndarray, np.ndarray]:
    urdf = str(Path(get_package_share_directory("tron_description")) / "urdf" / "tron2_sim.urdf")
    if arm == "left":
        joints = cfg["left_arm_joints"]
        ee = cfg["left_ee_link"]
    else:
        joints = cfg["right_arm_joints"]
        ee = cfg["right_ee_link"]
    chain = UrdfArmChain(urdf, cfg["base_link"], ee, joints)
    q = np.array([joint_map[j] for j in joints])
    return _pose_from_matrix(chain.fk(q))


def _sdk_pose(move_pose: dict, arm: str) -> tuple[np.ndarray, np.ndarray]:
    if arm == "left":
        pos = np.array(move_pose["left_position"], dtype=float)
        quat = sdk_arrays_to_xyzw_quat(move_pose["left_quat_wxyz"])
    else:
        pos = np.array(move_pose["right_position"], dtype=float)
        quat = sdk_arrays_to_xyzw_quat(move_pose["right_quat_wxyz"])
    return pos, quat


def _quat_to_rot(q: np.ndarray) -> np.ndarray:
    x, y, z, w = q
    return np.array(
        [
            [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
            [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
            [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
        ],
        dtype=float,
    )


def _print_arm_compare(
    arm: str,
    ee_link: str,
    fk_pos: np.ndarray,
    fk_quat: np.ndarray,
    sdk_pos: np.ndarray,
    sdk_quat: np.ndarray,
) -> None:
    dpos = sdk_pos - fk_pos
    dist_mm = float(np.linalg.norm(dpos) * 1000.0)
    dangle = quat_angle_deg(fk_quat, sdk_quat)
    dtool = _quat_to_rot(fk_quat).T @ dpos
    label = "左臂" if arm == "left" else "右臂"
    print(f"\n=== {label} ({ee_link}) @ base_Link ===")
    print(
        f"  FK  (joint+URDF): xyz=({fk_pos[0]:+.4f}, {fk_pos[1]:+.4f}, {fk_pos[2]:+.4f})  "
        f"quat=({fk_quat[0]:+.4f}, {fk_quat[1]:+.4f}, {fk_quat[2]:+.4f}, {fk_quat[3]:+.4f})"
    )
    print(
        f"  SDK (get_move_pose): xyz=({sdk_pos[0]:+.4f}, {sdk_pos[1]:+.4f}, {sdk_pos[2]:+.4f})  "
        f"quat=({sdk_quat[0]:+.4f}, {sdk_quat[1]:+.4f}, {sdk_quat[2]:+.4f}, {sdk_quat[3]:+.4f})"
    )
    print(
        f"  Δpos = ({dpos[0]*1000:+.1f}, {dpos[1]*1000:+.1f}, {dpos[2]*1000:+.1f}) mm  "
        f"|Δ|={dist_mm:.1f} mm   Δangle={dangle:.2f} deg"
    )
    print(
        f"  Δtool (grasper系) = ({dtool[0]*1000:+.1f}, {dtool[1]*1000:+.1f}, {dtool[2]*1000:+.1f}) mm"
    )


def compare_once(args: argparse.Namespace) -> None:
    cfg = _load_cfg()
    joint_map, move_pose = fetch_tcp_compare_snapshot_ws(
        args.ip, args.port, args.accid, args.timeout
    )
    arms = ["left", "right"] if args.arm == "both" else [args.arm]
    print("采样：同一 WS 连接内 request_get_joint_state → request_get_move_pose")
    for arm in arms:
        fk_pos, fk_quat = _fk_pose(joint_map, cfg, arm)
        sdk_pos, sdk_quat = _sdk_pose(move_pose, arm)
        ee = cfg["left_ee_link"] if arm == "left" else cfg["right_ee_link"]
        _print_arm_compare(arm, ee, fk_pos, fk_quat, sdk_pos, sdk_quat)


def main() -> None:
    parser = argparse.ArgumentParser(description="对比 FK 与 SDK get_move_pose TCP")
    parser.add_argument("--ip", default="10.192.1.2")
    parser.add_argument("--port", type=int, default=5000)
    parser.add_argument("--accid", default="DACH_TRON2A_130")
    parser.add_argument("--timeout", type=float, default=8.0)
    parser.add_argument("--arm", choices=("left", "right", "both"), default="both")
    parser.add_argument("--once", action="store_true", help="只采样一次")
    parser.add_argument("--loop", action="store_true", help="循环采样")
    parser.add_argument("--interval", type=float, default=2.0, help="循环间隔秒")
    args = parser.parse_args()

    if args.loop:
        print("循环对比 TCP（Ctrl+C 退出）...")
        while True:
            try:
                compare_once(args)
            except KeyboardInterrupt:
                print("\n退出")
                break
            except Exception as exc:
                print(f"[error] {exc}")
            time.sleep(max(args.interval, 0.2))
        return

    compare_once(args)
    if not args.once:
        print("\n提示: --loop 可持续对比；手眼 bringup 用 SDK 源: tcp_source:=sdk_pose")


if __name__ == "__main__":
    main()
