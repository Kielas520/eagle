"""Dex3 开合原语（简化版，不依赖 XR teleop 进程）。"""
from __future__ import annotations

import threading
import time
from enum import IntEnum
from typing import Literal

import numpy as np

from ..interface import HandController
from . import log

Dex3_Num_Motors = 7
Mode = Literal["dry_run", "sim", "real"]

# 开手/抓取默认值（G1D 真机录得，现场用 read_joints 覆盖）
DEFAULT_OPEN_Q = np.array([-0.083, -1.024, -1.603, 1.537, 1.714, 1.423, 1.736], dtype=float)
DEFAULT_GRASP_Q = np.array([-0.083, -0.218, -0.674, -0.041, 0.569, 0.005, -0.039], dtype=float)


class Dex3_1_Left_JointIndex(IntEnum):
    kLeftHandThumb0 = 0
    kLeftHandThumb1 = 1
    kLeftHandThumb2 = 2
    kLeftHandMiddle0 = 3
    kLeftHandMiddle1 = 4
    kLeftHandIndex0 = 5
    kLeftHandIndex1 = 6


class Dex3_1_Right_JointIndex(IntEnum):
    kRightHandThumb0 = 0
    kRightHandThumb1 = 1
    kRightHandThumb2 = 2
    kRightHandIndex0 = 3
    kRightHandIndex1 = 4
    kRightHandMiddle0 = 5
    kRightHandMiddle1 = 6


class Dex3Hand(HandController):
    """Dex3 灵巧手，实现 HandController Protocol。"""

    def __init__(
        self,
        mode: Mode = "dry_run",
        network_interface: str | None = None,
        open_q=None,
        grasp_q=None,
        hand: Literal["both", "left", "right"] = "right",
    ):
        self.mode = mode
        self.hand = hand
        self.open_q = np.asarray(open_q if open_q is not None else DEFAULT_OPEN_Q, dtype=float)
        self.grasp_q = np.asarray(grasp_q if grasp_q is not None else DEFAULT_GRASP_Q, dtype=float)
        self._left_q = self.open_q.copy()
        self._right_q = self.open_q.copy()
        self._real = None
        if mode == "real":
            from .dds import init_dds

            init_dds(network_interface)
            self._real = _RealDex3()
        log.info(f"[dex3] mode={mode} hand={hand}")

    def get_state(self) -> tuple[np.ndarray, np.ndarray]:
        if self._real is not None:
            return self._real.get_state()
        return self._left_q.copy(), self._right_q.copy()

    def set_q(self, left_q=None, right_q=None) -> None:
        if left_q is not None:
            self._left_q = np.asarray(left_q, dtype=float).reshape(-1)
        if right_q is not None:
            self._right_q = np.asarray(right_q, dtype=float).reshape(-1)
        log.info(
            f"[cmd] dex3_set L={[round(float(x), 2) for x in self._left_q]} "
            f"R={[round(float(x), 2) for x in self._right_q]}"
        )
        if self.mode == "dry_run":
            return
        if self.mode == "sim":
            return
        self._real.ctrl(self._left_q, self._right_q)

    def open(self) -> None:
        self._apply(self.open_q, label="dex3_open")

    def grasp_box(self) -> None:
        self._apply(self.grasp_q, label="dex3_grasp")

    def release(self) -> None:
        self.open()

    def _apply(self, q, label: str, duration_s: float = 0.4) -> None:
        q = np.asarray(q, dtype=float)
        left_now, right_now = self._left_q.copy(), self._right_q.copy()
        left_tgt, right_tgt = left_now.copy(), right_now.copy()
        if self.hand in ("both", "left"):
            left_tgt = q
        if self.hand in ("both", "right"):
            right_tgt = q
        log.info(f"[cmd] {label} opening≈{float(np.mean(q)):.2f}")

        if self.mode in ("dry_run", "sim"):
            self._left_q, self._right_q = left_tgt, right_tgt
            return

        # 插值：避免手指一步到位太快
        dt = 0.02
        steps = max(1, int(duration_s / dt))
        for i in range(1, steps + 1):
            a = i / steps
            li = (1 - a) * left_now + a * left_tgt
            ri = (1 - a) * right_now + a * right_tgt
            self.set_q(li, ri)
            time.sleep(dt)
        self._left_q, self._right_q = left_tgt, right_tgt

    def close(self) -> None:
        if self._real is not None:
            self._real.close()


class _RealDex3:
    def __init__(self):
        from unitree_sdk2py.core.channel import ChannelPublisher, ChannelSubscriber
        from unitree_sdk2py.idl.default import unitree_hg_msg_dds__HandCmd_
        from unitree_sdk2py.idl.unitree_hg.msg.dds_ import HandCmd_, HandState_

        self.left_pub = ChannelPublisher("rt/dex3/left/cmd", HandCmd_)
        self.left_pub.Init()
        self.right_pub = ChannelPublisher("rt/dex3/right/cmd", HandCmd_)
        self.right_pub.Init()
        self.left_sub = ChannelSubscriber("rt/dex3/left/state", HandState_)
        self.left_sub.Init()
        self.right_sub = ChannelSubscriber("rt/dex3/right/state", HandState_)
        self.right_sub.Init()

        self._left_state = np.zeros(Dex3_Num_Motors)
        self._right_state = np.zeros(Dex3_Num_Motors)
        self._running = True
        self._th = threading.Thread(target=self._sub_loop, daemon=True)
        self._th.start()

        self.left_msg = unitree_hg_msg_dds__HandCmd_()
        self.right_msg = unitree_hg_msg_dds__HandCmd_()
        for jid in Dex3_1_Left_JointIndex:
            mode = self._ris_mode(jid)
            self.left_msg.motor_cmd[jid].mode = mode
            self.left_msg.motor_cmd[jid].kp = 1.5
            self.left_msg.motor_cmd[jid].kd = 0.2
        for jid in Dex3_1_Right_JointIndex:
            mode = self._ris_mode(jid)
            self.right_msg.motor_cmd[jid].mode = mode
            self.right_msg.motor_cmd[jid].kp = 1.5
            self.right_msg.motor_cmd[jid].kd = 0.2
        log.info("[dex3] DDS 已连接")

    @staticmethod
    def _ris_mode(motor_id: int, status: int = 0x01, timeout: int = 0) -> int:
        return (motor_id & 0x0F) | ((status & 0x07) << 4) | ((timeout & 0x01) << 7)

    def _sub_loop(self):
        while self._running:
            lm = self.left_sub.Read()
            rm = self.right_sub.Read()
            if lm is not None:
                for idx, jid in enumerate(Dex3_1_Left_JointIndex):
                    self._left_state[idx] = lm.motor_state[jid].q
            if rm is not None:
                for idx, jid in enumerate(Dex3_1_Right_JointIndex):
                    self._right_state[idx] = rm.motor_state[jid].q
            time.sleep(0.01)

    def get_state(self):
        return self._left_state.copy(), self._right_state.copy()

    def ctrl(self, left_q, right_q):
        for idx, jid in enumerate(Dex3_1_Left_JointIndex):
            self.left_msg.motor_cmd[jid].q = float(left_q[idx])
        for idx, jid in enumerate(Dex3_1_Right_JointIndex):
            self.right_msg.motor_cmd[jid].q = float(right_q[idx])
        self.left_pub.Write(self.left_msg)
        self.right_pub.Write(self.right_msg)

    def close(self):
        # 释放手部电机：mode=0 关断，kp/kd=0 松力
        try:
            for jid in Dex3_1_Left_JointIndex:
                self.left_msg.motor_cmd[jid].mode = 0
                self.left_msg.motor_cmd[jid].kp = 0.0
                self.left_msg.motor_cmd[jid].kd = 0.0
            for jid in Dex3_1_Right_JointIndex:
                self.right_msg.motor_cmd[jid].mode = 0
                self.right_msg.motor_cmd[jid].kp = 0.0
                self.right_msg.motor_cmd[jid].kd = 0.0
            self.left_pub.Write(self.left_msg)
            self.right_pub.Write(self.right_msg)
        except Exception:
            pass
        self._running = False
