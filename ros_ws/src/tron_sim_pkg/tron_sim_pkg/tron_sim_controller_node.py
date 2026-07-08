#!/usr/bin/env python3
"""TRON2 RViz 仿真控制器：订阅 /tron/arm_cmd，IK 后发布 /joint_states。

安全：仅仿真，不连接真机；可关闭 motion_enabled；工作空间与关节步长限制。
"""

from __future__ import annotations

import math
from pathlib import Path
from typing import Any

import numpy as np
import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Pose
from rclpy.node import Node
from sensor_msgs.msg import JointState
from visualization_msgs.msg import Marker, MarkerArray

from tron_interfaces.msg import TronArmCmd
from tron_sim_pkg.urdf_arm_chain import UrdfArmChain, matrix_to_pose, pose_to_matrix


def _pose_to_matrix(pose: Pose) -> np.ndarray:
    return pose_to_matrix(
        (pose.position.x, pose.position.y, pose.position.z),
        (pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w),
    )


def _in_workspace(pos: np.ndarray, limits: dict[str, list[float]]) -> bool:
    return (
        limits["x"][0] <= pos[0] <= limits["x"][1]
        and limits["y"][0] <= pos[1] <= limits["y"][1]
        and limits["z"][0] <= pos[2] <= limits["z"][1]
    )


def _matrix_to_pose(T: np.ndarray) -> Pose:
    pos, quat = matrix_to_pose(T)
    p = Pose()
    p.position.x, p.position.y, p.position.z = float(pos[0]), float(pos[1]), float(pos[2])
    p.orientation.x = float(quat[0])
    p.orientation.y = float(quat[1])
    p.orientation.z = float(quat[2])
    p.orientation.w = float(quat[3])
    return p


class TronSimControllerNode(Node):
    def __init__(self) -> None:
        super().__init__("tron_sim_controller")

        desc_share = get_package_share_directory("tron_description")
        cfg_path = Path(desc_share) / "config" / "joint_names.yaml"
        with open(cfg_path, encoding="utf-8") as f:
            cfg: dict[str, Any] = yaml.safe_load(f)

        self.joint_names: list[str] = cfg["joint_names"]
        self.left_arm_joints: list[str] = cfg["left_arm_joints"]
        self.right_arm_joints: list[str] = cfg["right_arm_joints"]
        self.base_link = cfg["base_link"]
        urdf_path = str(Path(desc_share) / "urdf" / "tron2_sim.urdf")

        self.left_chain = UrdfArmChain(
            urdf_path, self.base_link, cfg["left_ee_link"], self.left_arm_joints
        )
        self.right_chain = UrdfArmChain(
            urdf_path, self.base_link, cfg["right_ee_link"], self.right_arm_joints
        )
        self.ws_left = cfg["workspace_left"]
        self.ws_right = cfg["workspace_right"]

        self.declare_parameter("motion_enabled", True)
        self.declare_parameter("sim_only", True)
        self.declare_parameter("max_joint_step_rad", 0.12)
        self.declare_parameter("publish_rate_hz", 30.0)
        self.declare_parameter("enforce_sdk_workspace", False)
        self.declare_parameter("arm_cmd_topic", "/tron/arm_cmd")
        self.declare_parameter("joint_mirror_topic", "/tron/joint_mirror")

        self.motion_enabled = bool(self.get_parameter("motion_enabled").value)
        self.sim_only = bool(self.get_parameter("sim_only").value)
        self.max_joint_step = float(self.get_parameter("max_joint_step_rad").value)
        rate = float(self.get_parameter("publish_rate_hz").value)
        arm_cmd_topic = str(self.get_parameter("arm_cmd_topic").value)
        joint_mirror_topic = str(self.get_parameter("joint_mirror_topic").value)
        self.enforce_workspace = bool(self.get_parameter("enforce_sdk_workspace").value)

        n = len(self.joint_names)
        self.q = np.zeros(n, dtype=float)
        sim_cfg_path = Path(get_package_share_directory("tron_sim_pkg")) / "config" / "tron_sim.yaml"
        if sim_cfg_path.exists():
            with open(sim_cfg_path, encoding="utf-8") as f:
                sim_cfg = yaml.safe_load(f) or {}
            for name, val in (sim_cfg.get("initial_joint_positions") or {}).items():
                if name in self.joint_names:
                    self.q[self._joint_index(name)] = float(val)
        self.q_cmd = self.q.copy()
        self.q_start = self.q.copy()
        self._blend_t = 1.0
        self._blend_duration = 0.0
        self._target_markers: list[tuple[str, Pose, bool]] = []

        self._joint_pub = self.create_publisher(JointState, "/joint_states", 10)
        self._marker_pub = self.create_publisher(MarkerArray, "/tron/target_markers", 10)
        self._ee_marker_pub = self.create_publisher(MarkerArray, "/tron/ee_markers", 10)
        self.create_subscription(TronArmCmd, arm_cmd_topic, self._arm_cmd_cb, 10)
        self.create_subscription(JointState, joint_mirror_topic, self._joint_mirror_cb, 10)
        self.create_timer(1.0 / rate, self._on_timer)
        self._publish_joint_state()

        self.get_logger().info(
            "TRON2 sim controller started | sim_only=%s motion_enabled=%s | EE=grasper_base_*"
            % (self.sim_only, self.motion_enabled)
        )
        if not self.sim_only:
            self.get_logger().error("sim_only=false 未支持，拒绝连接真机")

    def _joint_index(self, name: str) -> int:
        return self.joint_names.index(name)

    def _get_arm_q(self, joint_list: list[str]) -> np.ndarray:
        return np.array([self.q[self._joint_index(n)] for n in joint_list])

    def _set_arm_q(self, joint_list: list[str], values: np.ndarray) -> None:
        for name, val in zip(joint_list, values):
            self.q_cmd[self._joint_index(name)] = float(val)

    def _clamp_step(self, current: np.ndarray, target: np.ndarray, max_step: float | None = None) -> np.ndarray:
        step = self.max_joint_step if max_step is None else max_step
        if step < 0 or math.isinf(step):
            return target.copy()
        delta = np.clip(target - current, -step, step)
        return current + delta

    def _effective_max_step(self, msg: TronArmCmd) -> float:
        mjs = float(msg.max_joint_step)
        if mjs < 0.0:
            return float("inf")
        if mjs > 1e-6:
            return mjs
        return self.max_joint_step

    def _solve_arm(
        self,
        chain: UrdfArmChain,
        joint_list: list[str],
        target_pose: Pose,
        workspace: dict[str, list[float]],
        label: str,
        max_step: float | None = None,
    ) -> bool:
        target = _pose_to_matrix(target_pose)
        pos = target[:3, 3]
        if self.enforce_workspace and not _in_workspace(pos, workspace):
            self.get_logger().warn(
                f"{label} 目标超出 SDK 工作空间: pos={pos.tolist()} limits={workspace}"
            )
            return False

        seed = self._get_arm_q(joint_list)
        q_sol, ok, err = chain.ik_robust(target, seed)
        if not ok:
            self.get_logger().warn(f"{label} IK 失败 residual={err:.4f} pos={pos.tolist()}")
            return False

        q_safe = self._clamp_step(seed, q_sol, max_step)
        self._set_arm_q(joint_list, q_safe)
        self.get_logger().info(f"{label} IK ok residual={err:.4f} pos={pos.tolist()}")
        return True

    def _joint_mirror_cb(self, msg: JointState) -> None:
        """真机关节镜像：直接写入仿真关节（跳过 IK）。"""
        updated = 0
        for name, pos in zip(msg.name, msg.position):
            if name not in self.joint_names:
                continue
            idx = self._joint_index(name)
            self.q[idx] = float(pos)
            self.q_cmd[idx] = float(pos)
            updated += 1
        if updated:
            self.q_start = self.q.copy()
            self._blend_t = 1.0
            self.get_logger().info(f"关节镜像: 更新 {updated} 个关节")

    def _arm_cmd_cb(self, msg: TronArmCmd) -> None:
        if not self.motion_enabled:
            self.get_logger().warn("motion_enabled=false，忽略 arm_cmd")
            return
        if not self.sim_only:
            self.get_logger().error("拒绝非仿真指令")
            return

        if msg.mode == "stop":
            self._blend_t = 1.0
            self.get_logger().info("收到 stop，保持当前关节")
            return

        self.get_logger().info(
            f"收到 arm_cmd mode={msg.mode} duration={msg.duration:.2f}s "
            f"max_joint_step={msg.max_joint_step:.2f}"
        )

        changed = False
        markers: list[tuple[str, Pose, bool]] = []
        max_step = self._effective_max_step(msg)

        if msg.control_left:
            markers.append(("left", msg.left_pose, True))
            if self._solve_arm(
                self.left_chain, self.left_arm_joints, msg.left_pose, self.ws_left, "左臂", max_step
            ):
                changed = True
        if msg.control_right:
            markers.append(("right", msg.right_pose, True))
            if self._solve_arm(
                self.right_chain, self.right_arm_joints, msg.right_pose, self.ws_right, "右臂", max_step
            ):
                changed = True

        self._target_markers = markers

        if not changed:
            self.get_logger().warn("arm_cmd 未产生有效关节更新（可能 IK 失败）")
            return

        if msg.mode == "goto" and msg.duration > 1e-3:
            self.q_start = self.q.copy()
            self._blend_duration = float(msg.duration)
            self._blend_t = 0.0
        else:
            self.q = self.q_cmd.copy()
            self._blend_t = 1.0

    def _publish_joint_state(self) -> None:
        js = JointState()
        js.header.stamp = self.get_clock().now().to_msg()
        js.name = list(self.joint_names)
        js.position = [float(v) for v in self.q.tolist()]
        self._joint_pub.publish(js)

    def _on_timer(self) -> None:
        if self._blend_t < 1.0 and self._blend_duration > 0:
            dt = 1.0 / float(self.get_parameter("publish_rate_hz").value)
            self._blend_t = min(1.0, self._blend_t + dt / self._blend_duration)
            alpha = 0.5 - 0.5 * math.cos(math.pi * self._blend_t)  # ease in-out
            self.q = self.q_start + alpha * (self.q_cmd - self.q_start)
        else:
            self.q = self.q_cmd.copy()

        self._publish_joint_state()
        self._publish_markers()
        self._publish_ee_markers()

    def _publish_ee_markers(self) -> None:
        """当前 TCP 位姿（grasper_base_* @ base_Link），随 /joint_states 更新。"""
        stamp = self.get_clock().now().to_msg()
        arr = MarkerArray()
        q_left = self._get_arm_q(self.left_arm_joints)
        q_right = self._get_arm_q(self.right_arm_joints)
        specs = (
            ("L", self.left_chain.fk(q_left), (0.1, 0.95, 0.35)),
            ("R", self.right_chain.fk(q_right), (0.95, 0.35, 0.1)),
        )
        for i, (side, transform, rgb) in enumerate(specs):
            pose = _matrix_to_pose(transform)
            sphere = Marker()
            sphere.header.frame_id = self.base_link
            sphere.header.stamp = stamp
            sphere.ns = "tron_tcp"
            sphere.id = i * 2
            sphere.type = Marker.SPHERE
            sphere.action = Marker.ADD
            sphere.pose = pose
            sphere.scale.x = sphere.scale.y = sphere.scale.z = 0.03
            sphere.color.a = 0.9
            sphere.color.r, sphere.color.g, sphere.color.b = rgb

            arrow = Marker()
            arrow.header.frame_id = self.base_link
            arrow.header.stamp = stamp
            arrow.ns = "tron_tcp"
            arrow.id = i * 2 + 1
            arrow.type = Marker.ARROW
            arrow.action = Marker.ADD
            arrow.pose = pose
            arrow.scale.x = 0.08
            arrow.scale.y = 0.012
            arrow.scale.z = 0.012
            arrow.color.a = 0.85
            arrow.color.r, arrow.color.g, arrow.color.b = rgb

            label = Marker()
            label.header.frame_id = self.base_link
            label.header.stamp = stamp
            label.ns = "tron_tcp_label"
            label.id = i
            label.type = Marker.TEXT_VIEW_FACING
            label.action = Marker.ADD
            label.pose = pose
            label.pose.position.z += 0.05
            label.scale.z = 0.04
            label.color.a = 1.0
            label.color.r = label.color.g = label.color.b = 1.0
            label.text = f"TCP_{side} ({self.base_link})"

            arr.markers.extend([sphere, arrow, label])
        self._ee_marker_pub.publish(arr)

    def _publish_markers(self) -> None:
        if not self._target_markers:
            return
        arr = MarkerArray()
        stamp = self.get_clock().now().to_msg()
        for i, (side, pose, active) in enumerate(self._target_markers):
            if not active:
                continue
            m = Marker()
            m.header.frame_id = self.base_link
            m.header.stamp = stamp
            m.ns = "tron_target"
            m.id = i
            m.type = Marker.SPHERE
            m.action = Marker.ADD
            m.pose = pose
            m.scale.x = m.scale.y = m.scale.z = 0.04
            m.color.a = 0.85
            if side == "left":
                m.color.r, m.color.g, m.color.b = 0.1, 0.5, 1.0
            else:
                m.color.r, m.color.g, m.color.b = 1.0, 0.4, 0.1
            arr.markers.append(m)
        self._marker_pub.publish(arr)


def main() -> None:
    rclpy.init()
    node = TronSimControllerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
