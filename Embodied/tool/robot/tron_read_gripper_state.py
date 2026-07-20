#!/usr/bin/env python3
"""只读读取 TRON2 逐际二指夹爪状态（底层 SDK subscribeGripperState，不 publishGripperCmd）。

用法：
    conda activate locateanything
    cd ~/eagle/Embodied
    python tool/tron_read_gripper_state.py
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


class GripperStateReader:
    def __init__(self) -> None:
        self.event = threading.Event()
        self.latest: datatypes.GripperState | None = None

    def callback(self, state: datatypes.GripperState) -> None:
        self.latest = state
        self.event.set()


def main() -> int:
    parser = argparse.ArgumentParser(description="Read-only TRON2 2F gripper state")
    parser.add_argument("--ip", default="10.192.1.2")
    parser.add_argument("--timeout", type=float, default=8.0)
    args = parser.parse_args()

    os.environ.setdefault("ROBOT_TYPE", "DACH_TRON2A")

    robot = Robot(RobotType.Tron2)
    print(f"[info] ROBOT_TYPE={os.environ.get('ROBOT_TYPE')}")
    print(f"[info] connecting {args.ip} (read-only subscribeGripperState)")

    if not robot.init(args.ip):
        print("[error] robot.init failed", file=sys.stderr)
        return 1

    reader = GripperStateReader()
    robot.subscribeGripperState(partial(reader.callback))

    if not reader.event.wait(timeout=args.timeout):
        print("[error] timeout waiting for gripper state", file=sys.stderr)
        return 2

    state = reader.latest
    assert state is not None
    print("\n=== LimX 2F gripper state (SDK) ===")
    print(f"  stamp = {state.stamp}")
    print(f"  q     = {state.q}")
    print(f"  v     = {state.v}")
    print(f"  tau   = {state.tau}")
    if len(state.q) >= 2:
        print(f"  left_opening  ≈ {state.q[0]}")
        print(f"  right_opening ≈ {state.q[1]}")
    print("\n[ok]")
    os._exit(0)


if __name__ == "__main__":
    raise SystemExit(main())
