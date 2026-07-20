"""G1_23 臂控制：movej / movep（dry_run | sim | real）。"""
from __future__ import annotations

import json
import signal
import threading
import time
from pathlib import Path
from typing import Literal

import numpy as np

from ..interface import ArmController, ArmSide
from . import log
from .joints import (
    DEFAULT_HOME_Q,
    G1_23_ARM_DOF,
    G1_23_ARM_DOF_PER_SIDE,
    G1_23_JointArmIndex,
    G1_23_JointIndex,
    G1_23_Num_Motors,
)

Mode = Literal["dry_run", "sim", "real"]


class G1Arm(ArmController):
    """统一臂接口，实现 ArmController Protocol。

    - dry_run / sim：内存关节状态，不发 DDS（可跑 IK + 插值）
    - real：rt/arm_sdk PD（需 --yes）；Ctrl+C 尝试回阻尼保持当前 q
    """

    def __init__(
        self,
        mode: Mode = "dry_run",
        network_interface: str | None = None,
        control_hz: float = 50.0,
        joint_eps: float = 0.05,
        workspace_box: dict | None = None,
        home_q: list | None = None,
        enable_ik: bool = True,
        visualize: bool = False,
        mujoco_xml: str | None = None,
    ):
        self.mode = mode
        self.control_dt = 1.0 / control_hz
        self.joint_eps = joint_eps
        self.workspace_box = workspace_box or {
            "x": [0.0, 0.70],
            "y": [-0.60, 0.60],
            "z": [0.0, 1.30],
        }
        self._q = np.asarray(home_q if home_q is not None else DEFAULT_HOME_Q, dtype=float)
        assert self._q.shape[0] == G1_23_ARM_DOF
        self._tau = np.zeros(G1_23_ARM_DOF)
        self._ik = None
        self._real = None
        self._viz = None
        self._stop = False
        self._pub_thread = None

        if enable_ik and mode in ("dry_run", "sim", "real"):
            try:
                from src.ik.core.g1_ik import G1ArmIK

                self._ik = G1ArmIK()
                log.info("[arm] Pinocchio IK 就绪")
            except Exception as e:
                log.warn(f"[arm] IK 不可用（movep 将失败）: {e}")

        if visualize and mode in ("dry_run", "sim"):
            try:
                from .viz import G1MujocoViz

                self._viz = G1MujocoViz(xml_path=mujoco_xml, show=True)
                self._viz.set_arm_q(self._q)
            except Exception as e:
                log.warn(f"[arm] MuJoCo 可视化未启用: {e}")

        if mode == "real":
            self._init_real(network_interface)
            signal.signal(signal.SIGINT, self._on_sigint)

        log.info(f"[arm] mode={mode} viz={'on' if self._viz else 'off'}")

    # ── 状态 ──────────────────────────────────────
    def get_q(self) -> np.ndarray:
        if self.mode == "real" and self._real is not None:
            return self._real.get_dual_arm_q()
        return self._q.copy()

    def set_q_state(self, q) -> None:
        self._q = np.asarray(q, dtype=float).reshape(-1)
        if self.mode == "real" and self._real is not None:
            self._real.set_target(self._q, self._tau)

    def fk(self) -> dict | None:
        if self._ik is None:
            return None
        return self._ik.fk(self.get_q())

    def load_home(self, path: str | Path) -> np.ndarray:
        data = json.loads(Path(path).read_text())
        q = np.asarray(data.get("home_q") or data.get("q") or DEFAULT_HOME_Q, dtype=float)
        assert q.shape[0] == G1_23_ARM_DOF
        return q

    # ── MoveJ ─────────────────────────────────────
    def movej(
        self,
        q_target,
        duration_s: float = 2.0,
        arm: ArmSide = "both",
        wait: bool = True,
        tauff: np.ndarray | None = None,
    ) -> bool:
        q_now = self.get_q()
        q_tgt = np.asarray(q_target, dtype=float).reshape(-1)
        if q_tgt.shape[0] == G1_23_ARM_DOF_PER_SIDE:
            full = q_now.copy()
            if arm == "left":
                full[:5] = q_tgt
            elif arm == "right":
                full[5:] = q_tgt
            else:
                raise ValueError("单侧 5DoF 目标时 arm 须为 left 或 right")
            q_tgt = full
        assert q_tgt.shape[0] == G1_23_ARM_DOF

        if arm == "left":
            q_tgt = np.concatenate([q_tgt[:5], q_now[5:]])
        elif arm == "right":
            q_tgt = np.concatenate([q_now[:5], q_tgt[5:]])

        # 软限位粗夹（基于 URDF 时 IK 已限；此处防示教越界）
        q_tgt = np.clip(q_tgt, -2.5, 2.5)

        log.info(log.summarize_movej("movej", q_tgt, duration_s))
        if self.mode == "dry_run" and self._viz is None:
            # 仍更新虚拟状态，便于串联 movep
            self._q = q_tgt.copy()
            if self._ik is not None:
                fk = self._ik.fk(self._q)
                log.info(
                    f"[result] dry_run L={np.round(fk['left']['xyz'], 3).tolist()} "
                    f"R={np.round(fk['right']['xyz'], 3).tolist()}"
                )
            return True

        # dry_run+viz / sim / real：插值
        dur = duration_s
        if self.mode == "dry_run" and self._viz is not None and dur <= 0:
            dur = 1.0
        steps = max(1, int(dur / self.control_dt)) if dur > 0 else 1
        tau = np.zeros(G1_23_ARM_DOF) if tauff is None else np.asarray(tauff, dtype=float)
        for i in range(1, steps + 1):
            if self._stop:
                log.warn("movej 中断")
                return False
            a = i / steps
            q = (1 - a) * q_now + a * q_tgt
            self._q = q
            self._tau = tau
            if self._viz is not None:
                self._viz.set_arm_q(q)
            if self.mode == "real":
                self._real.set_target(q, tau)
            if dur > 0:
                time.sleep(self.control_dt)

        if wait and self.mode == "real":
            return self._wait_arrive(q_tgt)
        if self._ik is not None:
            fk = self._ik.fk(self.get_q())
            log.info(
                f"[result] ok=1 L={np.round(fk['left']['xyz'], 3).tolist()} "
                f"R={np.round(fk['right']['xyz'], 3).tolist()}"
            )
        return True

    def go_home(self, duration_s: float = 2.0, home_q=None) -> bool:
        q = np.asarray(home_q if home_q is not None else DEFAULT_HOME_Q, dtype=float)
        return self.movej(q, duration_s=duration_s)

    # ── MoveP ─────────────────────────────────────
    def movep(
        self,
        left_xyz=None,
        right_xyz=None,
        left_quat_xyzw=None,
        right_quat_xyzw=None,
        left_T=None,
        right_T=None,
        duration_s: float = 2.0,
        keep_other: bool = True,
    ) -> bool:
        """笛卡尔运动：IK → movej。未指定的一侧默认保持当前 FK 位姿。"""
        if self._ik is None:
            log.error("movep 需要 Pinocchio IK（conda activate lerobot）")
            return False

        fk0 = self._ik.fk(self.get_q())
        left_explicit = left_T is not None or left_xyz is not None
        right_explicit = right_T is not None or right_xyz is not None
        if left_T is None:
            if left_xyz is not None:
                left_T = _pose_to_T(left_xyz, left_quat_xyzw)
            elif keep_other:
                left_T = fk0["left"]["T"]
            else:
                raise ValueError("未指定 left 目标")
        if right_T is None:
            if right_xyz is not None:
                right_T = _pose_to_T(right_xyz, right_quat_xyzw)
            elif keep_other:
                right_T = fk0["right"]["T"]
            else:
                raise ValueError("未指定 right 目标")

        # 只检查显式指定的一侧，避免 home 附近 FK 触发误报
        if left_explicit and not self._in_workspace(left_T[:3, 3]):
            log.error(f"超工作空间盒 [left] xyz={left_T[:3, 3]}")
            return False
        if right_explicit and not self._in_workspace(right_T[:3, 3]):
            log.error(f"超工作空间盒 [right] xyz={right_T[:3, 3]}")
            return False

        xyz_show = right_T[:3, 3] if right_explicit else left_T[:3, 3]
        log.info(log.summarize_movep("movep", xyz_show, duration_s))

        ok, q_sol, tau, info = self._ik.solve(left_T=left_T, right_T=right_T, q_init=self.get_q())
        log.vprint(f"[IK] {info}")
        if not ok:
            log.error(f"movep abort: {info.get('reason')}")
            return False

        if self.mode == "dry_run" and self._viz is None:
            self._q = q_sol.copy()
            fk = self._ik.fk(self._q)
            log.info(
                f"[result] dry_run pos_err_mm L={info['pos_err_l_m']*1000:.1f} "
                f"R={info['pos_err_r_m']*1000:.1f} "
                f"Lxyz={np.round(fk['left']['xyz'], 3).tolist()} "
                f"Rxyz={np.round(fk['right']['xyz'], 3).tolist()}"
            )
            return True

        return self.movej(q_sol, duration_s=duration_s, tauff=tau)

    def _in_workspace(self, xyz) -> bool:
        x, y, z = [float(v) for v in xyz]
        box = self.workspace_box
        return (
            box["x"][0] <= x <= box["x"][1]
            and box["y"][0] <= y <= box["y"][1]
            and box["z"][0] <= z <= box["z"][1]
        )

    # ── Real DDS ──────────────────────────────────
    def _init_real(self, network_interface: str | None) -> None:
        from .dds import init_dds

        init_dds(network_interface)
        self._real = _RealArmSdk()
        self._q = self._real.get_dual_arm_q()
        log.info(f"[arm] real q={np.round(self._q, 3).tolist()}")

    def _wait_arrive(self, q_tgt, timeout_s: float = 5.0) -> bool:
        t0 = time.time()
        while time.time() - t0 < timeout_s:
            err = np.max(np.abs(self.get_q() - q_tgt))
            if err < self.joint_eps:
                log.info(f"[result] ok=1 joint_max_delta={err:.3f}")
                return True
            time.sleep(0.05)
        err = float(np.max(np.abs(self.get_q() - q_tgt)))
        log.warn(f"[result] ok=0 TIMEOUT joint_max_delta={err:.3f}")
        return False

    def _on_sigint(self, *_args):
        log.warn("SIGINT：停止插值，保持当前目标")
        self._stop = True

    def close(self) -> None:
        self._stop = True
        if self._viz is not None:
            self._viz.close()
            self._viz = None
        if self._real is not None:
            self._real.close()


class _RealArmSdk:
    """rt/arm_sdk 后台发布（对齐 G1_23_ArmController 精简版）。"""

    def __init__(self):
        from unitree_sdk2py.core.channel import ChannelPublisher, ChannelSubscriber
        from unitree_sdk2py.idl.default import unitree_hg_msg_dds__LowCmd_
        from unitree_sdk2py.idl.unitree_hg.msg.dds_ import LowCmd_, LowState_
        from unitree_sdk2py.utils.crc import CRC

        self._lock = threading.Lock()
        self.q_target = np.zeros(G1_23_ARM_DOF)
        self.tau_target = np.zeros(G1_23_ARM_DOF)
        self.control_dt = 1.0 / 250.0
        self.arm_velocity_limit = 15.0
        self._running = True

        self.lowcmd_publisher = ChannelPublisher("rt/arm_sdk", LowCmd_)
        self.lowcmd_publisher.Init()
        self.lowstate_subscriber = ChannelSubscriber("rt/lowstate", LowState_)
        self.lowstate_subscriber.Init()

        self._motor_q = np.zeros(G1_23_Num_Motors)
        self._motor_dq = np.zeros(G1_23_Num_Motors)
        self._got_state = False
        self._sub = threading.Thread(target=self._subscribe_loop, daemon=True)
        self._sub.start()
        t0 = time.time()
        while time.time() - t0 < 5.0:
            if self._got_state:
                break
            time.sleep(0.05)
        else:
            raise TimeoutError("未收到 rt/lowstate，检查网卡与机器人上电")

        self.crc = CRC()
        self.msg = unitree_hg_msg_dds__LowCmd_()
        self.msg.mode_pr = 0
        try:
            self.msg.mode_machine = self.lowstate_subscriber.Read().mode_machine
        except Exception:
            self.msg.mode_machine = 0

        arm_ids = {m.value for m in G1_23_JointArmIndex}
        for jid in G1_23_JointIndex:
            self.msg.motor_cmd[jid].mode = 1
            if jid.value in arm_ids:
                # 腕部更软
                if jid in (
                    G1_23_JointArmIndex.kLeftWristRoll,
                    G1_23_JointArmIndex.kRightWristRoll,
                ):
                    self.msg.motor_cmd[jid].kp = 40.0
                    self.msg.motor_cmd[jid].kd = 1.5
                else:
                    self.msg.motor_cmd[jid].kp = 80.0
                    self.msg.motor_cmd[jid].kd = 3.0
            else:
                self.msg.motor_cmd[jid].kp = 300.0
                self.msg.motor_cmd[jid].kd = 3.0
            self.msg.motor_cmd[jid].q = float(self._motor_q[jid])

        self.q_target = self.get_dual_arm_q()
        # arm_sdk 使能：NotUsedJoint0.q = 1
        self.msg.motor_cmd[G1_23_JointIndex.kNotUsedJoint0].q = 1.0

        self._pub = threading.Thread(target=self._publish_loop, daemon=True)
        self._pub.start()
        log.info("[arm] rt/arm_sdk 发布线程已启动")

    def _subscribe_loop(self):
        while self._running:
            msg = self.lowstate_subscriber.Read()
            if msg is not None:
                for i in range(min(G1_23_Num_Motors, len(msg.motor_state))):
                    self._motor_q[i] = msg.motor_state[i].q
                    self._motor_dq[i] = msg.motor_state[i].dq
                self._got_state = True
            time.sleep(0.002)

    def get_dual_arm_q(self) -> np.ndarray:
        return np.array([self._motor_q[i] for i in G1_23_JointArmIndex], dtype=float)

    def set_target(self, q, tau=None):
        with self._lock:
            self.q_target = np.asarray(q, dtype=float).reshape(-1)
            if tau is not None:
                self.tau_target = np.asarray(tau, dtype=float).reshape(-1)

    def _clip(self, target_q):
        current = self.get_dual_arm_q()
        delta = target_q - current
        scale = np.max(np.abs(delta)) / (self.arm_velocity_limit * self.control_dt)
        if scale > 1.0:
            return current + delta / scale
        return target_q

    def _publish_loop(self):
        while self._running:
            t0 = time.time()
            with self._lock:
                q_tgt = self.q_target.copy()
                tau = self.tau_target.copy()
            q_cmd = self._clip(q_tgt)
            for idx, jid in enumerate(G1_23_JointArmIndex):
                self.msg.motor_cmd[jid].q = float(q_cmd[idx])
                self.msg.motor_cmd[jid].dq = 0.0
                self.msg.motor_cmd[jid].tau = float(tau[idx])
            self.msg.motor_cmd[G1_23_JointIndex.kNotUsedJoint0].q = 1.0
            self.msg.crc = self.crc.Crc(self.msg)
            self.lowcmd_publisher.Write(self.msg)
            time.sleep(max(0.0, self.control_dt - (time.time() - t0)))

    def close(self):
        self._running = False
        # 释放 arm_sdk
        try:
            self.msg.motor_cmd[G1_23_JointIndex.kNotUsedJoint0].q = 0.0
            self.msg.crc = self.crc.Crc(self.msg)
            self.lowcmd_publisher.Write(self.msg)
        except Exception:
            pass


def _pose_to_T(xyz, quat_xyzw=None) -> np.ndarray:
    """xyz + quat(xyzw) → 4x4。quat 默认单位四元数。"""
    T = np.eye(4)
    T[:3, 3] = np.asarray(xyz, dtype=float).reshape(3)
    if quat_xyzw is None:
        return T
    x, y, z, w = [float(v) for v in quat_xyzw]
    T[:3, :3] = np.array(
        [
            [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
            [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
            [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
        ],
        dtype=float,
    )
    return T
