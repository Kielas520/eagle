#!/usr/bin/env python3
"""G1D 臂被动示教：持续发 kp=kd=0，才能像拖动一样掰到目标位。

为何开机「调试模式」仍托不动、会垂下来？
  - 语音「调试模式」= 释放 AI/运控，允许发 rt/lowcmd
  - 不等于 TRON2 那种「拖动示教」；电机默认仍有阻尼/力矩，手臂受重力垂下
  - 必须持续发被动指令（mode=0, kp=0, kd=0），才能手掰定位

用法（急停在旁）：
  source ~/eagle/Unload/env.sh
  python tools/teach/teach_passive.py --iface enxXXXX
  # 拖到目标姿态后，另开终端：
  #   python tools/teach/read_joints.py --iface enxXXXX --save home
  # 本进程 Ctrl+C 结束被动

安全：只把手臂（及可选腰）设为被动；腿保持当前位置锁定。
"""

from __future__ import annotations

import argparse
import signal
import sys
import time
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from src.robot.core.dds import init_dds
from src.robot.core.joints import G1_23_JointArmIndex, G1_23_JointIndex, G1_23_Num_Motors

# 与 data_collection JOINT_GROUPS["arms"] 一致：15–28（含腕占位）
ARM_PASSIVE_IDS = list(range(15, 29))
LEG_IDS = list(range(0, 12))
WAIST_IDS = list(range(12, 15))


def enter_debug_mode() -> None:
    """对齐 data_collection：ReleaseMode，直到无运控占用。"""
    try:
        from unitree_sdk2py.comm.motion_switcher.motion_switcher_client import (
            MotionSwitcherClient,
        )
    except ImportError:
        print("[WARN] MotionSwitcherClient 不可用，跳过（请确认已进调试模式）")
        return

    msc = MotionSwitcherClient()
    msc.SetTimeout(5.0)
    msc.Init()
    status, result = msc.CheckMode()
    while result and result.get("name"):
        print(f"[info] 释放模式: {result.get('name')}")
        msc.ReleaseMode()
        time.sleep(1.0)
        status, result = msc.CheckMode()
    print("[ok] 已进入调试/开发模式（可发 rt/lowcmd）")


def main() -> int:
    ap = argparse.ArgumentParser(description="G1D 臂被动示教（只读姿态用 read_joints）")
    ap.add_argument("--iface", default=None, help="DDS 网卡")
    ap.add_argument(
        "--group",
        choices=("arms", "upper_body"),
        default="arms",
        help="被动关节：arms=仅臂（推荐）；upper_body=腰+臂",
    )
    ap.add_argument("--hz", type=float, default=50.0, help="被动指令频率（须持续发）")
    ap.add_argument("--yes", action="store_true", help="跳过确认")
    args = ap.parse_args()

    if not args.yes:
        print(
            "=== G1D 被动示教 ===\n"
            "  • 将持续向 rt/lowcmd 发指令（臂被动，腿锁定）\n"
            "  • 请清空周围，手放急停\n"
            "  • 确认无其它程序占用 lowcmd/arm_sdk（遥操作、replay 等）\n"
        )
        ans = input("输入 yes 继续: ").strip().lower()
        if ans != "yes":
            print("已取消")
            return 0

    init_dds(args.iface)
    enter_debug_mode()

    from unitree_sdk2py.core.channel import ChannelPublisher, ChannelSubscriber
    from unitree_sdk2py.idl.default import unitree_hg_msg_dds__LowCmd_
    from unitree_sdk2py.idl.unitree_hg.msg.dds_ import LowCmd_, LowState_
    from unitree_sdk2py.utils.crc import CRC

    sub = ChannelSubscriber("rt/lowstate", LowState_)
    sub.Init()
    pub = ChannelPublisher("rt/lowcmd", LowCmd_)
    pub.Init()
    crc = CRC()
    cmd = unitree_hg_msg_dds__LowCmd_()
    cmd.mode_pr = 0

    # 等一帧状态
    motor_q = np.zeros(G1_23_Num_Motors)
    mode_machine = 0
    t0 = time.time()
    while time.time() - t0 < 5.0:
        msg = sub.Read()
        if msg is not None:
            mode_machine = int(getattr(msg, "mode_machine", 0) or 0)
            for i in range(min(G1_23_Num_Motors, len(msg.motor_state))):
                motor_q[i] = msg.motor_state[i].q
            break
        time.sleep(0.05)
    else:
        print("[error] 未收到 rt/lowstate", file=sys.stderr)
        return 1

    passive_ids = set(ARM_PASSIVE_IDS if args.group == "arms" else ARM_PASSIVE_IDS + WAIST_IDS)
    # 锁定：腿 +（若仅 arms）腰，保持当前位置
    lock_ids = set(LEG_IDS)
    if args.group == "arms":
        lock_ids |= set(WAIST_IDS)

    stop = False

    def _sig(*_a):
        nonlocal stop
        stop = True

    signal.signal(signal.SIGINT, _sig)

    print(
        f"[ok] 被动示教运行中 group={args.group} @{args.hz:.0f}Hz\n"
        "  现在可双手托住小臂缓慢拖动到目标位（会因重力下垂，请托住）\n"
        "  另开终端保存：\n"
        f"    python tools/teach/read_joints.py --iface {args.iface or '$UNLOAD_NETWORK_INTERFACE'} --save home\n"
        "  Ctrl+C 结束被动\n"
    )

    dt = 1.0 / args.hz
    while not stop:
        msg = sub.Read()
        if msg is not None:
            mode_machine = int(getattr(msg, "mode_machine", mode_machine) or mode_machine)
            for i in range(min(G1_23_Num_Motors, len(msg.motor_state))):
                motor_q[i] = msg.motor_state[i].q

        cmd.mode_machine = mode_machine
        for i in range(G1_23_Num_Motors):
            if i in passive_ids:
                cmd.motor_cmd[i].mode = 0
                cmd.motor_cmd[i].q = 0.0
                cmd.motor_cmd[i].dq = 0.0
                cmd.motor_cmd[i].tau = 0.0
                cmd.motor_cmd[i].kp = 0.0
                cmd.motor_cmd[i].kd = 0.0
            elif i in lock_ids:
                # 腿/腰锁当前角，防固定底座以外乱动
                cmd.motor_cmd[i].mode = 1
                cmd.motor_cmd[i].q = float(motor_q[i])
                cmd.motor_cmd[i].dq = 0.0
                cmd.motor_cmd[i].tau = 0.0
                cmd.motor_cmd[i].kp = 300.0
                cmd.motor_cmd[i].kd = 3.0
            else:
                cmd.motor_cmd[i].mode = 1
                cmd.motor_cmd[i].q = float(motor_q[i])
                cmd.motor_cmd[i].dq = 0.0
                cmd.motor_cmd[i].tau = 0.0
                cmd.motor_cmd[i].kp = 80.0
                cmd.motor_cmd[i].kd = 3.0

        cmd.crc = crc.Crc(cmd)
        pub.Write(cmd)
        time.sleep(dt)

    print("[ok] 已停止被动指令。关节可能再次变沉/回垂，请尽快 read_joints --save")
    # 打印当前臂角便于核对
    arm = [float(motor_q[i]) for i in G1_23_JointArmIndex]
    print(f"  当前 arm_q ≈ {[round(x, 4) for x in arm]}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
