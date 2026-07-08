#!/usr/bin/env python3
"""只读读取 TRON2 关节角（底层 SDK subscribeRobotState，不发送任何控制指令）。

用法：
    conda activate locateanything
    cd ~/eagle/Embodied
    PYTHONUNBUFFERED=1 python tool/tron_read_joint_state.py
"""
from __future__ import annotations

import argparse
import os
import sys
import threading
from functools import partial

import limxsdk.datatypes as datatypes
import limxsdk.robot.Robot as Robot
import limxsdk.robot.RobotType as RobotType

JOINT_NAMES_16 = [
    "proximal_pitch_L_Joint",
    "proximal_roll_L_Joint",
    "proximal_yaw_L_Joint",
    "elbow_L_Joint",
    "wrist_yaw_L_Joint",
    "wrist_pitch_L_Joint",
    "wrist_roll_L_Joint",
    "proximal_pitch_R_Joint",
    "proximal_roll_R_Joint",
    "proximal_yaw_R_Joint",
    "elbow_R_Joint",
    "wrist_yaw_R_Joint",
    "wrist_pitch_R_Joint",
    "wrist_roll_R_Joint",
    "head_pitch_Joint",
    "head_yaw_Joint",
]


class JointStateReader:
    def __init__(self) -> None:
        self.event = threading.Event()
        self.latest: datatypes.RobotState | None = None

    def callback(self, robot_state: datatypes.RobotState) -> None:
        if len(robot_state.q) < 14:
            return
        self.latest = robot_state
        self.event.set()


def main() -> int:
    parser = argparse.ArgumentParser(description="Read-only TRON2 joint state")
    parser.add_argument("--ip", default="10.192.1.2")
    parser.add_argument("--timeout", type=float, default=8.0)
    args = parser.parse_args()

    os.environ.setdefault("ROBOT_TYPE", "DACH_TRON2A")

    robot = Robot(RobotType.Tron2)
    print(f"[info] ROBOT_TYPE={os.environ.get('ROBOT_TYPE')}")
    print(f"[info] connecting to {args.ip} (read-only, no publishRobotCmd)...")

    if not robot.init(args.ip):
        print("[error] robot.init failed", file=sys.stderr)
        return 1

    print(f"[info] motor_number={robot.getMotorNumber()}")
    print(f"[info] motor_names={robot.getMotorNames()}")

    reader = JointStateReader()
    robot.subscribeRobotState(partial(reader.callback))

    if not reader.event.wait(timeout=args.timeout):
        print("[error] timeout waiting for robot state", file=sys.stderr)
        return 2

    state = reader.latest
    assert state is not None
    names = state.motor_names if state.motor_names else JOINT_NAMES_16
    print("\n=== joint state (rad) ===")
    for i in range(len(state.q)):
        name = names[i] if i < len(names) else f"joint_{i}"
        q = state.q[i]
        dq = state.dq[i] if i < len(state.dq) else float("nan")
        print(f"  [{i:2d}] {name:28s}  q={q:+.4f}  dq={dq:+.4f}")

    print(f"\n[ok] stamp={state.stamp}  n={len(state.q)}")
    os._exit(0)


if __name__ == "__main__":
    raise SystemExit(main())
