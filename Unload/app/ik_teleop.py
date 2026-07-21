#!/usr/bin/env python3
"""交互式 IK 仿真：键盘移动目标，右臂 IK 跟随。

  conda activate locateanything && source env.sh
  pip install opencv-python
  python app/ik_teleop.py

  W/S: 前后  A/D: 左右  R/F: 上下  Q/ESC: 退出
  MuJoCo 窗口看手臂，cv2 小窗看按键提示。
"""
from __future__ import annotations

import sys
import time
from pathlib import Path

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from src.robot.core import G1Arm
from src.robot.core.log import info
from src.viz.core import G1MujocoViz

STEP = 0.02


def _get_fk_quat(fk: dict) -> tuple:
    import pinocchio as pin
    T = fk["right"]["T"]
    q = pin.Quaternion(T[:3, :3])
    return (q.x, q.y, q.z, q.w)


def _draw_target(viz, xyz: np.ndarray):
    if viz is None or viz.viewer is None or not viz.viewer.is_running():
        return
    scn = viz.viewer.user_scn
    if scn.maxgeom < 1:
        scn.maxgeom = 1
    scn.ngeom = 1
    viz._mujoco.mjv_initGeom(
        scn.geoms[0], viz._mujoco.mjtGeom.mjGEOM_SPHERE,
        np.array([0.025, 0.025, 0.025], dtype=float),
        np.array([xyz[0], xyz[1], xyz[2] + 0.793], dtype=float),
        np.eye(3).flatten(),
        np.array([1.0, 0.2, 0.2, 0.85], dtype=float),
    )


def _mk_panel(target: np.ndarray) -> np.ndarray:
    """画一个 300×400 的面板提示当前目标位置"""
    img = np.zeros((300, 400, 3), dtype=np.uint8) + 40
    lines = [
        "IK Teleop",
        "",
        f"Target: [{target[0]:.3f}, {target[1]:.3f}, {target[2]:.3f}]",
        "",
        "W / UP    : forward  (+X)",
        "S / DOWN  : backward (-X)",
        "A / LEFT  : left     (+Y)",
        "D / RIGHT : right    (-Y)",
        "R         : up       (+Z)",
        "F         : down     (-Z)",
        "Q / ESC   : quit",
    ]
    for i, line in enumerate(lines):
        cv2.putText(img, line, (20, 30 + i * 24),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.55, (200, 200, 200), 1)
    return img


def main() -> int:
    info("=== IK 交互仿真 (cv2 面板) ===")
    viz = G1MujocoViz(show=True)
    arm = G1Arm(mode="sim", enable_ik=True, viz=viz)
    if arm._ik is None:
        info("[ERROR] Pinocchio IK 未加载")
        return 1

    fk0 = arm.fk()
    target = fk0["right"]["xyz"].copy()

    cv2.namedWindow("IK Control")
    info(f"初始: xyz={np.round(target, 3).tolist()}")

    try:
        while viz is not None and viz.viewer is not None:
            if not viz.viewer.is_running():
                break

            # cv2 按键
            key = cv2.waitKey(1) & 0xFF
            if key in (ord('q'), 27):  # Q 或 ESC
                break
            moved = False
            if key in (ord('w'), 82):    # W 或 ↑
                target[0] += STEP; moved = True
            elif key in (ord('s'), 84):  # S 或 ↓
                target[0] -= STEP; moved = True
            elif key in (ord('a'), 81):  # A 或 ←
                target[1] += STEP; moved = True
            elif key in (ord('d'), 83):  # D 或 →
                target[1] -= STEP; moved = True
            elif key == ord('r'):
                target[2] += STEP; moved = True
            elif key == ord('f'):
                target[2] -= STEP; moved = True

            target = np.clip(target, [0.20, -0.45, 0.0], [0.55, 0.15, 0.60])

            if moved:
                fk_now = arm.fk()
                if fk_now is not None:
                    q_now = _get_fk_quat(fk_now)
                    ok = arm.movep(right_xyz=target, right_quat_xyzw=q_now, duration_s=0.2)
                    if not ok:
                        target = fk_now["right"]["xyz"].copy()

            _draw_target(viz, target)

            # 刷新面板
            panel = _mk_panel(target)
            cv2.imshow("IK Control", panel)

        return 0
    finally:
        arm.close()
        cv2.destroyAllWindows()


if __name__ == "__main__":
    raise SystemExit(main())
