"""G1D 臂 IK：Pinocchio + CasADi（对齐 LeRobot / xr_teleoperate G1D_ArmIK）。"""
from __future__ import annotations

import os
from collections import deque
from pathlib import Path

import numpy as np

from ..config import default_cache_path, default_urdf_paths
from ..interface import IKSolver

# G1D ARM DOF 常量
G1D_ARM_DOF = 14


class WeightedMovingFilter:
    def __init__(self, weights, data_size: int = 14):
        self._weights = np.asarray(weights, dtype=float)
        self._window_size = len(self._weights)
        self._data_size = data_size
        self._filtered_data = np.zeros(data_size)
        self._queue: deque = deque(maxlen=self._window_size)

    def add_data(self, new_data):
        new_data = np.asarray(new_data, dtype=float)
        assert new_data.shape[0] == self._data_size
        if len(self._queue) > 0 and np.array_equal(new_data, self._queue[-1]):
            return
        self._queue.append(new_data)
        if len(self._queue) < self._window_size:
            self._filtered_data = new_data.copy()
            return
        arr = np.array(self._queue)
        self._filtered_data = arr.T @ self._weights

    @property
    def filtered_data(self):
        return self._filtered_data


class G1ArmIK(IKSolver):
    """双臂 TCP → 10DoF 关节角。实现 IKSolver Protocol。"""

    def __init__(
        self,
        urdf_path: str | Path | None = None,
        model_dir: str | Path | None = None,
        cache_dir: str | Path | None = None,
        ee_offset_m: float = 0.20,
    ):
        import casadi
        import pinocchio as pin
        from pinocchio import casadi as cpin

        self._pin = pin
        self._casadi = casadi
        self._cpin = cpin

        if urdf_path is None or model_dir is None:
            _urdf, _model_dir = default_urdf_paths()
            urdf_path = urdf_path or _urdf
            model_dir = model_dir or _model_dir
        self.urdf_path = Path(urdf_path)
        self.model_dir = Path(model_dir)
        if not self.urdf_path.is_file():
            raise FileNotFoundError(
                f"G1D URDF 未找到: {self.urdf_path}\n"
                "请确认 DATA_COLLECTION_ROOT/third_party/xr_teleoperate 已克隆。"
            )

        cache_root = Path(cache_dir) if cache_dir else default_cache_path()
        cache_root.parent.mkdir(parents=True, exist_ok=True)
        self.cache_path = cache_root if cache_root.suffix == ".pkl" else cache_root / "g1_23_model_cache.pkl"

        if self.cache_path.is_file():
            print(f"[IK] 加载缓存 {self.cache_path}")
            self.robot, self.reduced_robot = self._load_cache()
        else:
            print(f"[IK] 加载 URDF {self.urdf_path}（首次较慢）")
            self.robot = pin.RobotWrapper.BuildFromURDF(str(self.urdf_path), str(self.model_dir))
            lock_ids = [
                # 腿 12
                "left_hip_pitch_joint", "left_hip_roll_joint", "left_hip_yaw_joint",
                "left_knee_joint", "left_ankle_pitch_joint", "left_ankle_roll_joint",
                "right_hip_pitch_joint", "right_hip_roll_joint", "right_hip_yaw_joint",
                "right_knee_joint", "right_ankle_pitch_joint", "right_ankle_roll_joint",
                # 腰 3
                "waist_yaw_joint", "waist_roll_joint", "waist_pitch_joint",
                # 手 14（不参与 IK，固定零位）
                "left_hand_thumb_0_joint", "left_hand_thumb_1_joint", "left_hand_thumb_2_joint",
                "left_hand_index_0_joint", "left_hand_index_1_joint",
                "left_hand_middle_0_joint", "left_hand_middle_1_joint",
                "right_hand_thumb_0_joint", "right_hand_thumb_1_joint", "right_hand_thumb_2_joint",
                "right_hand_index_0_joint", "right_hand_index_1_joint",
                "right_hand_middle_0_joint", "right_hand_middle_1_joint",
            ]
            self.reduced_robot = self.robot.buildReducedRobot(
                list_of_joints_to_lock=lock_ids,
                reference_configuration=np.zeros(self.robot.model.nq),
            )
            self.reduced_robot.model.addFrame(
                pin.Frame(
                    "L_ee",
                    self.reduced_robot.model.getJointId("left_wrist_roll_joint"),
                    pin.SE3(np.eye(3), np.array([ee_offset_m, 0.0, 0.0])),
                    pin.FrameType.OP_FRAME,
                )
            )
            self.reduced_robot.model.addFrame(
                pin.Frame(
                    "R_ee",
                    self.reduced_robot.model.getJointId("right_wrist_roll_joint"),
                    pin.SE3(np.eye(3), np.array([ee_offset_m, 0.0, 0.0])),
                    pin.FrameType.OP_FRAME,
                )
            )
            self._save_cache()

        self.cmodel = cpin.Model(self.reduced_robot.model)
        self.cdata = self.cmodel.createData()
        self.cq = casadi.SX.sym("q", self.reduced_robot.model.nq, 1)
        self.cTf_l = casadi.SX.sym("tf_l", 4, 4)
        self.cTf_r = casadi.SX.sym("tf_r", 4, 4)
        cpin.framesForwardKinematics(self.cmodel, self.cdata, self.cq)

        self.L_hand_id = self.reduced_robot.model.getFrameId("L_ee")
        self.R_hand_id = self.reduced_robot.model.getFrameId("R_ee")

        self.translational_error = casadi.Function(
            "translational_error",
            [self.cq, self.cTf_l, self.cTf_r],
            [
                casadi.vertcat(
                    self.cdata.oMf[self.L_hand_id].translation - self.cTf_l[:3, 3],
                    self.cdata.oMf[self.R_hand_id].translation - self.cTf_r[:3, 3],
                )
            ],
        )
        self.rotational_error = casadi.Function(
            "rotational_error",
            [self.cq, self.cTf_l, self.cTf_r],
            [
                casadi.vertcat(
                    cpin.log3(self.cdata.oMf[self.L_hand_id].rotation @ self.cTf_l[:3, :3].T),
                    cpin.log3(self.cdata.oMf[self.R_hand_id].rotation @ self.cTf_r[:3, :3].T),
                )
            ],
        )

        self.opti = casadi.Opti()
        self.var_q = self.opti.variable(self.reduced_robot.model.nq)
        self.var_q_last = self.opti.parameter(self.reduced_robot.model.nq)
        self.param_tf_l = self.opti.parameter(4, 4)
        self.param_tf_r = self.opti.parameter(4, 4)
        t_cost = casadi.sumsqr(self.translational_error(self.var_q, self.param_tf_l, self.param_tf_r))
        r_cost = casadi.sumsqr(self.rotational_error(self.var_q, self.param_tf_l, self.param_tf_r))
        reg = casadi.sumsqr(self.var_q)
        smooth = casadi.sumsqr(self.var_q - self.var_q_last)
        self.opti.subject_to(
            self.opti.bounded(
                self.reduced_robot.model.lowerPositionLimit,
                self.var_q,
                self.reduced_robot.model.upperPositionLimit,
            )
        )
        self.opti.minimize(50 * t_cost + 0.5 * r_cost + 0.02 * reg + 0.1 * smooth)
        self.opti.solver(
            "ipopt",
            {
                "expand": True,
                "print_time": False,
                "calc_lam_p": False,
                "ipopt.print_level": 0,
                "ipopt.max_iter": 50,
                "ipopt.tol": 1e-4,
            },
        )

        assert self.reduced_robot.model.nq == G1D_ARM_DOF, (
            f"期望 nq={G1D_ARM_DOF}, 得到 {self.reduced_robot.model.nq}"
        )
        self.init_data = np.zeros(G1D_ARM_DOF)
        self.smooth_filter = WeightedMovingFilter(np.array([0.4, 0.3, 0.2, 0.1]), G1D_ARM_DOF)
        self._data = self.reduced_robot.model.createData()

    def _save_cache(self) -> None:
        import pickle

        with open(self.cache_path, "wb") as f:
            pickle.dump(
                {"robot_model": self.robot.model, "reduced_model": self.reduced_robot.model},
                f,
            )
        print(f"[IK] 缓存已写 {self.cache_path}")

    def _load_cache(self):
        import pickle

        pin = self._pin
        with open(self.cache_path, "rb") as f:
            data = pickle.load(f)
        robot = pin.RobotWrapper()
        robot.model = data["robot_model"]
        robot.data = robot.model.createData()
        reduced = pin.RobotWrapper()
        reduced.model = data["reduced_model"]
        reduced.data = reduced.model.createData()
        return robot, reduced

    def fk(self, q) -> dict:
        """返回左右 EE 的 xyz 与 4x4。"""
        pin = self._pin
        q = np.asarray(q, dtype=float).reshape(-1)
        pin.framesForwardKinematics(self.reduced_robot.model, self._data, q)
        out = {}
        for name, fid in (("left", self.L_hand_id), ("right", self.R_hand_id)):
            oMf = self._data.oMf[fid]
            T = oMf.homogeneous.copy()
            out[name] = {"xyz": T[:3, 3].copy(), "T": T}
        return out

    def solve(
        self,
        left_T: np.ndarray | None = None,
        right_T: np.ndarray | None = None,
        q_init: np.ndarray | None = None,
        pos_tol_m: float = 0.02,
        rot_tol_rad: float = 0.25,
    ) -> tuple[bool, np.ndarray, np.ndarray, dict]:
        """求解 IK。实现 IKSolver Protocol。

        Returns:
            ok, q (10,), tau (10,), info dict
        """
        pin = self._pin
        if q_init is not None:
            self.init_data = np.asarray(q_init, dtype=float).reshape(-1)
        fk0 = self.fk(self.init_data)
        if left_T is None:
            left_T = fk0["left"]["T"]
        if right_T is None:
            right_T = fk0["right"]["T"]
        left_T = np.asarray(left_T, dtype=float)
        right_T = np.asarray(right_T, dtype=float)

        self.opti.set_initial(self.var_q, self.init_data)
        self.opti.set_value(self.param_tf_l, left_T)
        self.opti.set_value(self.param_tf_r, right_T)
        self.opti.set_value(self.var_q_last, self.init_data)

        converged = True
        try:
            self.opti.solve()
            sol_q = np.asarray(self.opti.value(self.var_q), dtype=float).reshape(-1)
        except Exception as e:
            converged = False
            print(f"[ERROR] IK solver: {e}")
            try:
                sol_q = np.asarray(self.opti.debug.value(self.var_q), dtype=float).reshape(-1)
            except Exception:
                return False, self.init_data.copy(), np.zeros(G1D_ARM_DOF), {"reason": "IK_FAIL"}

        self.smooth_filter.add_data(sol_q)
        sol_q = np.asarray(self.smooth_filter.filtered_data, dtype=float).reshape(-1)
        self.init_data = sol_q.copy()

        tau = pin.rnea(
            self.reduced_robot.model,
            self._data,
            sol_q,
            np.zeros(self.reduced_robot.model.nv),
            np.zeros(self.reduced_robot.model.nv),
        )

        fk1 = self.fk(sol_q)
        pos_err_l = float(np.linalg.norm(fk1["left"]["xyz"] - left_T[:3, 3]))
        pos_err_r = float(np.linalg.norm(fk1["right"]["xyz"] - right_T[:3, 3]))
        rot_err_l = float(np.linalg.norm(pin.log3(fk1["left"]["T"][:3, :3] @ left_T[:3, :3].T)))
        rot_err_r = float(np.linalg.norm(pin.log3(fk1["right"]["T"][:3, :3] @ right_T[:3, :3].T)))
        ok = (
            converged
            and pos_err_l <= pos_tol_m
            and pos_err_r <= pos_tol_m
            and rot_err_l <= rot_tol_rad
            and rot_err_r <= rot_tol_rad
        )
        info = {
            "pos_err_l_m": pos_err_l,
            "pos_err_r_m": pos_err_r,
            "rot_err_l_rad": rot_err_l,
            "rot_err_r_rad": rot_err_r,
            "converged": converged,
            "reason": "OK" if ok else "IK_FAIL",
        }
        if not ok:
            print(
                f"[WARN] IK_FAIL pos_err L={pos_err_l*1000:.1f}mm R={pos_err_r*1000:.1f}mm "
                f"rot L={np.degrees(rot_err_l):.1f}° R={np.degrees(rot_err_r):.1f}°"
            )
        return ok, sol_q, np.asarray(tau, dtype=float).reshape(-1), info


def pose_to_T(xyz, quat_xyzw=None) -> np.ndarray:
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
