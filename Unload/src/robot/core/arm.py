"""G1D 臂控制：movej / movep（dry_run | sim | real）。"""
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
    G1D_ARM_DOF,
    G1D_ARM_DOF_PER_SIDE,
    G1D_JointArmIndex,
    G1D_JointIndex,
    G1D_NUM_MOTORS,
    G1D_KP_ARM,
    G1D_KD_ARM,
    G1D_KP_LOCK,
    G1D_KD_LOCK,
    G1D_KP_WAIST,
    G1D_KD_WAIST,
)

Mode = Literal["dry_run", "sim", "real"]


def _load_workspace() -> dict:
    try:
        from ..config import load_defaults
        cfg = load_defaults()
        return cfg["robot"]["arm"]["workspace"]
    except Exception:
        return {"x": [-0.50, 0.80], "y": [-0.80, 0.80], "z": [-0.80, 1.50]}


class G1Arm(ArmController):
    """G1D 臂控制，实现 ArmController Protocol。

    - dry_run / sim：内存关节状态，不发 DDS（可跑 IK + 插值）
    - real：rt/lowcmd PD（需 --yes）；Ctrl+C 释放控制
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
        self.workspace_box = workspace_box or _load_workspace()
        self._q = np.asarray(home_q if home_q is not None else DEFAULT_HOME_Q, dtype=float)
        assert self._q.shape[0] == G1D_ARM_DOF, f"期望 {G1D_ARM_DOF}DoF, 得到 {self._q.shape[0]}"
        self._tau = np.zeros(G1D_ARM_DOF)
        self._ik = None
        self._real = None
        self._viz = None
        self._stop = False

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

    def fk(self) -> dict | None:
        if self._ik is None:
            return None
        return self._ik.fk(self.get_q())

    def load_home(self, path: str | Path) -> np.ndarray:
        data = json.loads(Path(path).read_text())
        q = np.asarray(data.get("home_q") or data.get("q") or DEFAULT_HOME_Q, dtype=float)
        assert q.shape[0] == G1D_ARM_DOF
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

        if q_tgt.shape[0] == G1D_ARM_DOF_PER_SIDE:
            full = q_now.copy()
            if arm == "left":
                full[:7] = q_tgt
            elif arm == "right":
                full[7:] = q_tgt
            else:
                raise ValueError("单侧 7DoF 目标时 arm 须为 left 或 right")
            q_tgt = full
        assert q_tgt.shape[0] == G1D_ARM_DOF, f"期望 {G1D_ARM_DOF}DoF, 得到 {q_tgt.shape[0]}"

        if arm == "left":
            q_tgt = np.concatenate([q_tgt[:7], q_now[7:]])
        elif arm == "right":
            q_tgt = np.concatenate([q_now[:7], q_tgt[7:]])

        q_tgt = np.clip(q_tgt, -2.5, 2.5)

        log.info(log.summarize_movej("movej", q_tgt, duration_s))
        if self.mode == "dry_run" and self._viz is None:
            self._q = q_tgt.copy()
            if self._ik is not None:
                fk = self._ik.fk(self._q)
                log.info(
                    f"[result] dry_run L={np.round(fk['left']['xyz'], 3).tolist()} "
                    f"R={np.round(fk['right']['xyz'], 3).tolist()}"
                )
            return True

        dur = duration_s
        if self.mode == "dry_run" and self._viz is not None and dur <= 0:
            dur = 1.0
        steps = max(1, int(dur / self.control_dt)) if dur > 0 else 1
        tau = np.zeros(G1D_ARM_DOF) if tauff is None else np.asarray(tauff, dtype=float)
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
                if self._ik is not None:
                    self._viz.viewer.user_scn.ngeom = 0  # 清上一帧
                    fk = self._ik.fk(q)
                    self._viz.draw_tcp_axes(fk["right"]["xyz"], fk["right"]["T"])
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
        if self._ik is None:
            log.error("movep 需要 Pinocchio IK（conda activate locateanything）")
            return False

        fk0 = self._ik.fk(self.get_q())
        left_explicit = left_T is not None or left_xyz is not None
        right_explicit = right_T is not None or right_xyz is not None
        if left_T is None:
            if left_xyz is not None:
                left_T = _make_target_T(left_xyz, left_quat_xyzw, fk0["left"]["T"][:3, :3])
            elif keep_other:
                left_T = fk0["left"]["T"]
            else:
                raise ValueError("未指定 left 目标")
        if right_T is None:
            if right_xyz is not None:
                right_T = _make_target_T(right_xyz, right_quat_xyzw, fk0["right"]["T"][:3, :3])
            elif keep_other:
                right_T = fk0["right"]["T"]
            else:
                raise ValueError("未指定 right 目标")

        if left_explicit and not self._in_workspace(left_T[:3, 3]):
            log.error(f"超工作空间盒 [left] xyz={left_T[:3, 3]}")
            return False
        if right_explicit and not self._in_workspace(right_T[:3, 3]):
            log.error(f"超工作空间盒 [right] xyz={right_T[:3, 3]}")
            return False

        xyz_show = right_T[:3, 3] if right_explicit else left_T[:3, 3]
        log.info(log.summarize_movep("movep", xyz_show, duration_s))

        return self._movep_segmented(left_T, right_T, duration_s, depth=0)

    def _movep_segmented(self, left_T, right_T, duration_s, depth=0):
        """IK 路径分段：直解失败时对半分，递归尝试。"""
        ok, q_sol, tau, info = self._ik.solve(left_T=left_T, right_T=right_T, q_init=self.get_q())
        log.vprint(f"[IK] depth={depth} {info}")
        if ok:
            if self.mode == "dry_run" and self._viz is None:
                self._q = q_sol.copy()
                return True
            return self.movej(q_sol, duration_s=duration_s, tauff=tau)

        if depth >= 4:
            log.error(f"movep abort (depth={depth}): {info.get('reason')}")
            return False

        # 对半分：取当前位置到目标的中间点
        fk_now = self._ik.fk(self.get_q())
        mid_L = _lerp_T(fk_now["left"]["T"], left_T, 0.5)
        mid_R = _lerp_T(fk_now["right"]["T"], right_T, 0.5)
        half_t = duration_s / 2.0

        log.info(f"[movep] 分段 depth={depth}，试中点")
        if not self._movep_segmented(mid_L, mid_R, half_t, depth + 1):
            return False
        return self._movep_segmented(left_T, right_T, half_t, depth + 1)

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
        log.warn("SIGINT：停止插值，释放控制")
        self._stop = True

    def close(self) -> None:
        self._stop = True
        if self._viz is not None:
            self._viz.close()
            self._viz = None
        if self._real is not None:
            self._real.close()


class _RealArmSdk:
    """rt/lowcmd 后台发布（G1D 官方例程对齐）。500Hz 控制频率。"""

    def __init__(self):
        from unitree_sdk2py.core.channel import ChannelPublisher, ChannelSubscriber
        from unitree_sdk2py.idl.default import unitree_hg_msg_dds__LowCmd_
        from unitree_sdk2py.idl.unitree_hg.msg.dds_ import LowCmd_, LowState_
        from unitree_sdk2py.utils.crc import CRC

        self._lock = threading.Lock()
        self.q_target = np.zeros(G1D_ARM_DOF)
        self.tau_target = np.zeros(G1D_ARM_DOF)
        # G1D 官方频率: 500Hz (dt=0.002)
        self.control_dt = 2.0 / 1000.0
        self.arm_velocity_limit = 15.0
        self._running = True

        self.lowcmd_publisher = ChannelPublisher("rt/lowcmd", LowCmd_)
        self.lowcmd_publisher.Init()
        self.lowstate_subscriber = ChannelSubscriber("rt/lowstate", LowState_)
        self.lowstate_subscriber.Init()

        self._motor_q = np.zeros(G1D_NUM_MOTORS)
        self._motor_dq = np.zeros(G1D_NUM_MOTORS)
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

        # 初始化所有 29 个电机指令
        leg_ids = set(range(0, 12))   # 0~11 腿（G1D 固定底座）
        waist_ids = {12, 14}           # 腰 yaw / pitch（13=roll 无效）
        arm_ids = {m.value for m in G1D_JointArmIndex}  # 15~28

        for jid_val in range(G1D_NUM_MOTORS):
            self.msg.motor_cmd[jid_val].mode = 1
            self.msg.motor_cmd[jid_val].dq = 0.0
            self.msg.motor_cmd[jid_val].tau = 0.0
            self.msg.motor_cmd[jid_val].q = float(self._motor_q[jid_val])

            if jid_val in arm_ids:
                self.msg.motor_cmd[jid_val].kp = G1D_KP_ARM
                self.msg.motor_cmd[jid_val].kd = G1D_KD_ARM
            elif jid_val in waist_ids:
                self.msg.motor_cmd[jid_val].kp = G1D_KP_WAIST
                self.msg.motor_cmd[jid_val].kd = G1D_KD_WAIST
            elif jid_val in leg_ids:
                self.msg.motor_cmd[jid_val].kp = G1D_KP_LOCK
                self.msg.motor_cmd[jid_val].kd = G1D_KD_LOCK
            else:
                # 无效位（13 等）
                self.msg.motor_cmd[jid_val].kp = 0.0
                self.msg.motor_cmd[jid_val].kd = 0.0

        self.q_target = self.get_dual_arm_q()

        self._pub = threading.Thread(target=self._publish_loop, daemon=True)
        self._pub.start()
        log.info("[arm] rt/lowcmd 发布线程已启动 (500Hz)")

    def _subscribe_loop(self):
        while self._running:
            msg = self.lowstate_subscriber.Read()
            if msg is not None:
                for i in range(min(G1D_NUM_MOTORS, len(msg.motor_state))):
                    self._motor_q[i] = msg.motor_state[i].q
                    self._motor_dq[i] = msg.motor_state[i].dq
                self._got_state = True
            time.sleep(0.002)

    def get_dual_arm_q(self) -> np.ndarray:
        return np.array([self._motor_q[i] for i in G1D_JointArmIndex], dtype=float)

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
            for idx, jid in enumerate(G1D_JointArmIndex):
                self.msg.motor_cmd[jid].q = float(q_cmd[idx])
                self.msg.motor_cmd[jid].dq = 0.0
                self.msg.motor_cmd[jid].tau = float(tau[idx])
            self.msg.crc = self.crc.Crc(self.msg)
            self.lowcmd_publisher.Write(self.msg)
            time.sleep(max(0.0, self.control_dt - (time.time() - t0)))

    def close(self):
        self._running = False
        # 释放控制：所有臂电机 mode=0
        try:
            for jid in G1D_JointArmIndex:
                self.msg.motor_cmd[jid].mode = 0
            self.msg.crc = self.crc.Crc(self.msg)
            self.lowcmd_publisher.Write(self.msg)
        except Exception:
            pass


def _lerp_T(T_from, T_to, a):
    """两个 4x4 矩阵线性插值：平移插值，旋转 SLERP。"""
    from scipy.spatial.transform import Rotation, Slerp
    T = np.eye(4)
    T[:3, 3] = (1 - a) * T_from[:3, 3] + a * T_to[:3, 3]
    r_from = Rotation.from_matrix(T_from[:3, :3])
    r_to = Rotation.from_matrix(T_to[:3, :3])
    slerp = Slerp([0, 1], Rotation.concatenate([r_from, r_to]))
    T[:3, :3] = slerp(a).as_matrix()
    return T


def _make_target_T(xyz, quat_xyzw=None, current_rot=None):
    """构造目标 4x4：给定 xyz + 可选四元数 + fallback 当前朝向。"""
    if quat_xyzw is not None:
        return _pose_to_T(xyz, quat_xyzw)
    T = np.eye(4)
    T[:3, 3] = np.asarray(xyz, dtype=float).reshape(3)
    if current_rot is not None:
        T[:3, :3] = np.asarray(current_rot, dtype=float)
    return T


def _pose_to_T(xyz, quat_xyzw=None) -> np.ndarray:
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
