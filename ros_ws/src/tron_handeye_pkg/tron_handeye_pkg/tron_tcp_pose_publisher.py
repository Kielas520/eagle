#!/usr/bin/env python3
"""TRON2 只读 TCP 位姿发布（对标 UR5 的 /end_pose）。

source 选项：
  ws         — request_get_joint_state → URDF FK → grasper_base_* @ base_Link
  sdk_pose   — request_get_move_pose（SDK 3.6.6，与 MoveP 同系）
  joint_states — 订阅 /joint_states 再 FK

不发送任何运动或夹爪控制指令。
"""

from __future__ import annotations

from pathlib import Path

import numpy as np
import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Pose, PoseStamped, Quaternion
from rclpy.node import Node
from sensor_msgs.msg import JointState

from tron_sim_pkg.tron_ws_joints import fetch_joint_state_ws, fetch_move_pose_ws
from tron_sim_pkg.urdf_arm_chain import UrdfArmChain, matrix_to_pose


def _pose_from_matrix(T: np.ndarray) -> Pose:
    pos, quat = matrix_to_pose(T)
    p = Pose()
    p.position.x, p.position.y, p.position.z = float(pos[0]), float(pos[1]), float(pos[2])
    p.orientation = Quaternion(
        x=float(quat[0]), y=float(quat[1]), z=float(quat[2]), w=float(quat[3])
    )
    return p


def _pose_from_sdk(position: list[float], quat_wxyz: list[float]) -> Pose:
    w, x, y, z = (float(v) for v in quat_wxyz)
    p = Pose()
    p.position.x, p.position.y, p.position.z = (float(v) for v in position)
    p.orientation = Quaternion(x=x, y=y, z=z, w=w)
    return p


class TronTcpPosePublisher(Node):
    def __init__(self) -> None:
        super().__init__("tron_tcp_pose_publisher")

        self.declare_parameter("source", "ws")
        self.declare_parameter("arm", "right")
        self.declare_parameter("frame_id", "base_Link")
        self.declare_parameter("topic", "/end_pose")
        self.declare_parameter("rate_hz", 10.0)
        self.declare_parameter("robot_ip", "10.192.1.2")
        self.declare_parameter("accid", "DACH_TRON2A_130")
        self.declare_parameter("ws_port", 5000)
        self.declare_parameter("ws_timeout", 8.0)
        self.declare_parameter("joint_states_topic", "/joint_states")

        self.source = str(self.get_parameter("source").value)
        self.arm = str(self.get_parameter("arm").value).lower()
        self.frame_id = str(self.get_parameter("frame_id").value)
        self.topic = str(self.get_parameter("topic").value)
        self.rate_hz = float(self.get_parameter("rate_hz").value)
        self.robot_ip = str(self.get_parameter("robot_ip").value)
        self.accid = str(self.get_parameter("accid").value)
        self.ws_port = int(self.get_parameter("ws_port").value)
        self.ws_timeout = float(self.get_parameter("ws_timeout").value)
        self.joint_states_topic = str(self.get_parameter("joint_states_topic").value)

        cfg_path = Path(get_package_share_directory("tron_description")) / "config" / "joint_names.yaml"
        with open(cfg_path, encoding="utf-8") as f:
            cfg = yaml.safe_load(f)
        self.joint_names: list[str] = cfg["joint_names"]
        if self.arm == "left":
            self.arm_joints = cfg["left_arm_joints"]
            self.ee_link = cfg["left_ee_link"]
            self.arm_label = "左臂"
        elif self.arm == "right":
            self.arm_joints = cfg["right_arm_joints"]
            self.ee_link = cfg["right_ee_link"]
            self.arm_label = "右臂"
        else:
            raise ValueError(f"未知 arm={self.arm}，可选 left/right")

        self.chain: UrdfArmChain | None = None
        if self.source in ("ws", "joint_states"):
            urdf_path = str(Path(get_package_share_directory("tron_description")) / "urdf" / "tron2_sim.urdf")
            self.chain = UrdfArmChain(urdf_path, cfg["base_link"], self.ee_link, self.arm_joints)

        self._joint_map: dict[str, float] = {n: 0.0 for n in self.joint_names}
        self._have_joints = False

        self._pub = self.create_publisher(PoseStamped, self.topic, 10)

        if self.source in ("ws", "sdk_pose"):
            period = 1.0 / self.rate_hz if self.rate_hz > 0 else 0.1
            self.create_timer(period, self._on_timer_ws)
            if self.source == "sdk_pose":
                self.get_logger().info(
                    f"只读 SDK get_move_pose | {self.arm_label} → {self.topic} "
                    f"frame={self.frame_id} ip={self.robot_ip}"
                )
            else:
                self.get_logger().info(
                    f"只读 WebSocket FK | {self.arm_label} {self.ee_link} → {self.topic} "
                    f"frame={self.frame_id} ip={self.robot_ip}"
                )
        elif self.source == "joint_states":
            self.create_subscription(JointState, self.joint_states_topic, self._on_joint_states, 10)
            self.get_logger().info(
                f"订阅 {self.joint_states_topic} | {self.arm_label} {self.ee_link} → {self.topic}"
            )
        else:
            raise ValueError(f"未知 source={self.source}，可选 ws/sdk_pose/joint_states")

    def _publish_pose(self, pose: Pose) -> None:
        msg = PoseStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.frame_id
        msg.pose = pose
        self._pub.publish(msg)

    def _update_joint_map(self, joint_map: dict[str, float]) -> None:
        for name in self.joint_names:
            if name in joint_map:
                self._joint_map[name] = float(joint_map[name])
        self._have_joints = True

    def _publish_tcp_fk(self) -> None:
        if not self._have_joints or self.chain is None:
            return
        q = np.array([self._joint_map[j] for j in self.arm_joints])
        self._publish_pose(_pose_from_matrix(self.chain.fk(q)))

    def _on_joint_states(self, msg: JointState) -> None:
        joint_map = {n: p for n, p in zip(msg.name, msg.position)}
        self._update_joint_map(joint_map)
        self._publish_tcp_fk()

    def _on_timer_ws(self) -> None:
        if self.source == "sdk_pose":
            try:
                move_pose = fetch_move_pose_ws(
                    self.robot_ip, self.ws_port, self.accid, self.ws_timeout
                )
            except Exception as exc:
                self.get_logger().warning(f"WebSocket get_move_pose 失败: {exc}")
                return
            if self.arm == "left":
                pose = _pose_from_sdk(move_pose["left_position"], move_pose["left_quat_wxyz"])
            else:
                pose = _pose_from_sdk(move_pose["right_position"], move_pose["right_quat_wxyz"])
            self._publish_pose(pose)
            return

        try:
            joint_map = fetch_joint_state_ws(
                self.robot_ip, self.ws_port, self.accid, self.ws_timeout
            )
        except Exception as exc:
            self.get_logger().warning(f"WebSocket 只读关节失败: {exc}")
            return
        self._update_joint_map(joint_map)
        self._publish_tcp_fk()


def main() -> None:
    rclpy.init()
    node = TronTcpPosePublisher()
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
