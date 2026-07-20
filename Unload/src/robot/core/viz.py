"""G1 MuJoCo 可视化（对齐 TRON2 RViz：只看运动学姿态，不跑动力学）。

模型：xr_teleoperate `g1_body29_hand14.xml`（mesh 齐全）。
控制：G1D 的 G1_23 双臂 10DoF；腕 pitch/yaw 固定 0；腿/腰固定站立。
"""
from __future__ import annotations

import os
import time
from pathlib import Path

import numpy as np

from . import log
from .joints import G1_23_ARM_DOF

# 与 G1Arm / G1_23_JointArmIndex 顺序一致
ARM_JOINT_NAMES = [
    "left_shoulder_pitch_joint",
    "left_shoulder_roll_joint",
    "left_shoulder_yaw_joint",
    "left_elbow_joint",
    "left_wrist_roll_joint",
    "right_shoulder_pitch_joint",
    "right_shoulder_roll_joint",
    "right_shoulder_yaw_joint",
    "right_elbow_joint",
    "right_wrist_roll_joint",
]

# G1_29 模型多出来的腕关节，G1_23 固定为 0
EXTRA_WRIST_ZERO = [
    "left_wrist_pitch_joint",
    "left_wrist_yaw_joint",
    "right_wrist_pitch_joint",
    "right_wrist_yaw_joint",
]


def _default_xml() -> Path:
    # 优先项目内 assets（自包含）
    local = Path(__file__).resolve().parents[3] / "tools" / "assets" / "g1" / "g1_body29_hand14.xml"
    if local.is_file():
        return local
    # fallback: data_collection third_party
    root = Path(os.environ.get("DATA_COLLECTION_ROOT", Path.home() / "data_collection"))
    return root / "third_party" / "xr_teleoperate" / "assets" / "g1" / "g1_body29_hand14.xml"


class G1MujocoViz:
    """被动查看器：`set_arm_q` → `mj_forward` → `viewer.sync`。"""

    def __init__(self, xml_path: str | Path | None = None, show: bool = True):
        import mujoco

        self._mujoco = mujoco
        xml_path = Path(xml_path) if xml_path else _default_xml()
        if not xml_path.is_file():
            raise FileNotFoundError(f"MuJoCo XML 未找到: {xml_path}")

        # meshdir 相对 XML 所在目录
        self.model = mujoco.MjModel.from_xml_path(str(xml_path))
        self.data = mujoco.MjData(self.model)
        self._jnt_adr: dict[str, int] = {}
        for name in ARM_JOINT_NAMES + EXTRA_WRIST_ZERO:
            jid = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_JOINT, name)
            if jid < 0:
                raise RuntimeError(f"模型中无关节: {name}")
            self._jnt_adr[name] = int(self.model.jnt_qposadr[jid])

        # 锁定浮动基座：站立姿态，仅运动学刷新（不 mj_step）
        self._pin_floating_base()
        for name in EXTRA_WRIST_ZERO:
            self.data.qpos[self._jnt_adr[name]] = 0.0
        mujoco.mj_forward(self.model, self.data)

        self.viewer = None
        self._show = show
        if show:
            try:
                import mujoco.viewer

                self.viewer = mujoco.viewer.launch_passive(
                    self.model,
                    self.data,
                    show_left_ui=False,
                    show_right_ui=True,
                )
                # 稍等窗口起来
                time.sleep(0.3)
                self.viewer.sync()
                log.info(f"[mujoco] 可视化窗口已开  model={xml_path.name}")
            except Exception as e:
                log.warn(f"[mujoco] 无法打开 viewer（无 DISPLAY？）: {e}")
                self.viewer = None
        else:
            log.info("[mujoco] 仅加载模型（无窗口）")

    def _pin_floating_base(self) -> None:
        """freejoint: pos(3) + quat(4)。保持站立，零速度。"""
        mujoco = self._mujoco
        jid = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_JOINT, "floating_base_joint")
        if jid < 0:
            return
        adr = int(self.model.jnt_qposadr[jid])
        # 与 XML pelvis pos z≈0.793 一致
        self.data.qpos[adr : adr + 3] = np.array([0.0, 0.0, 0.793])
        self.data.qpos[adr + 3 : adr + 7] = np.array([1.0, 0.0, 0.0, 0.0])  # wxyz
        self.data.qvel[:] = 0.0

    def set_arm_q(self, q10) -> None:
        q10 = np.asarray(q10, dtype=float).reshape(-1)
        if q10.shape[0] != G1_23_ARM_DOF:
            raise ValueError(f"期望 {G1_23_ARM_DOF}DoF, 得到 {q10.shape[0]}")
        self._pin_floating_base()
        for name, val in zip(ARM_JOINT_NAMES, q10):
            self.data.qpos[self._jnt_adr[name]] = float(val)
        for name in EXTRA_WRIST_ZERO:
            self.data.qpos[self._jnt_adr[name]] = 0.0
        self._mujoco.mj_forward(self.model, self.data)
        if self.viewer is not None:
            if not self.viewer.is_running():
                return
            self.viewer.sync()

    def set_hand_q(self, left7=None, right7=None) -> None:
        """可选：刷新 Dex3 指关节（名称与 XML 一致时才写）。"""
        mujoco = self._mujoco
        mapping_l = [
            "left_hand_thumb_0_joint",
            "left_hand_thumb_1_joint",
            "left_hand_thumb_2_joint",
            "left_hand_middle_0_joint",
            "left_hand_middle_1_joint",
            "left_hand_index_0_joint",
            "left_hand_index_1_joint",
        ]
        mapping_r = [
            "right_hand_thumb_0_joint",
            "right_hand_thumb_1_joint",
            "right_hand_thumb_2_joint",
            "right_hand_index_0_joint",
            "right_hand_index_1_joint",
            "right_hand_middle_0_joint",
            "right_hand_middle_1_joint",
        ]
        for names, qs in ((mapping_l, left7), (mapping_r, right7)):
            if qs is None:
                continue
            qs = np.asarray(qs, dtype=float).reshape(-1)
            for name, val in zip(names, qs):
                jid = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_JOINT, name)
                if jid < 0:
                    continue
                adr = int(self.model.jnt_qposadr[jid])
                self.data.qpos[adr] = float(val)
        mujoco.mj_forward(self.model, self.data)
        if self.viewer is not None and self.viewer.is_running():
            self.viewer.sync()

    @property
    def is_open(self) -> bool:
        return self.viewer is not None and self.viewer.is_running()

    def close(self) -> None:
        if self.viewer is not None:
            try:
                self.viewer.close()
            except Exception:
                pass
            self.viewer = None
            log.info("[mujoco] 窗口已关")
