#!/usr/bin/env python3
"""从真机只读关节角 → URDF FK 算 TCP → 发布 /tron/arm_cmd 驱动 RViz 仿真。

真机只读，不发送运动指令。需先启动：
    ros2 launch tron_sim_pkg tron_rviz_sim.launch.py

用法：
    # 推荐入口（自动 conda + ROS 环境）
    bash ~/eagle/Embodied/tool/mirror_real_to_sim.sh --print-only
    bash ~/eagle/Embodied/tool/mirror_real_to_sim.sh --mode joints
    bash ~/eagle/Embodied/tool/mirror_real_to_sim.sh --mode tcp --duration 2

    # 或直接调用（需 conda activate locateanything + source setup_eagle_ros.sh）
    python -m tron_sim_pkg.tron_mirror_real_tcp --print-only
    python -m tron_sim_pkg.tron_mirror_real_tcp --mode tcp --duration 2
    python -m tron_sim_pkg.tron_mirror_real_tcp --mode joints

    注意：勿用 ros2 run（系统 Python 无 websocket-client）。
"""

from __future__ import annotations

import argparse
import time
from pathlib import Path

import numpy as np
import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Pose, Quaternion
from rclpy.node import Node
from sensor_msgs.msg import JointState

from tron_interfaces.msg import TronArmCmd
from tron_sim_pkg.tron_ws_joints import fetch_joint_state_ws
from tron_sim_pkg.urdf_arm_chain import UrdfArmChain, matrix_to_pose


def _pose_from_matrix(T: np.ndarray) -> Pose:
    pos, quat = matrix_to_pose(T)
    p = Pose()
    p.position.x, p.position.y, p.position.z = float(pos[0]), float(pos[1]), float(pos[2])
    p.orientation = Quaternion(
        x=float(quat[0]), y=float(quat[1]), z=float(quat[2]), w=float(quat[3])
    )
    return p


def _load_cfg() -> dict:
    desc_share = get_package_share_directory("tron_description")
    with open(Path(desc_share) / "config" / "joint_names.yaml", encoding="utf-8") as f:
        return yaml.safe_load(f)


def _compute_tcp(joint_map: dict[str, float], cfg: dict) -> tuple[Pose, Pose]:
    urdf = str(Path(get_package_share_directory("tron_description")) / "urdf" / "tron2_sim.urdf")
    left_joints = cfg["left_arm_joints"]
    right_joints = cfg["right_arm_joints"]
    left_chain = UrdfArmChain(urdf, cfg["base_link"], cfg["left_ee_link"], left_joints)
    right_chain = UrdfArmChain(urdf, cfg["base_link"], cfg["right_ee_link"], right_joints)
    q_left = np.array([joint_map[j] for j in left_joints])
    q_right = np.array([joint_map[j] for j in right_joints])
    return _pose_from_matrix(left_chain.fk(q_left)), _pose_from_matrix(right_chain.fk(q_right))


def _print_tcp(left: Pose, right: Pose, joint_map: dict[str, float]) -> None:
    print("\n=== 真机 TCP (base_Link, grasper_base_*) ===")
    print(
        f"  左  xyz=({left.position.x:+.4f}, {left.position.y:+.4f}, {left.position.z:+.4f})  "
        f"quat=({left.orientation.x:+.4f}, {left.orientation.y:+.4f}, "
        f"{left.orientation.z:+.4f}, {left.orientation.w:+.4f})"
    )
    print(
        f"  右  xyz=({right.position.x:+.4f}, {right.position.y:+.4f}, {right.position.z:+.4f})  "
        f"quat=({right.orientation.x:+.4f}, {right.orientation.y:+.4f}, "
        f"{right.orientation.z:+.4f}, {right.orientation.w:+.4f})"
    )
    print("\n=== 关节角 (rad) ===")
    for name, val in joint_map.items():
        print(f"  {name:28s}  q={val:+.4f}")


def _fetch_and_compute(args: argparse.Namespace) -> tuple[dict, dict, Pose, Pose]:
    cfg = _load_cfg()
    joint_map = fetch_joint_state_ws(args.ip, args.port, args.accid, args.timeout)
    left_pose, right_pose = _compute_tcp(joint_map, cfg)
    return cfg, joint_map, left_pose, right_pose


def _wait_for_subscribers(pub, node: Node, timeout: float = 3.0) -> bool:
    """等待至少一个订阅者连接（避免首包丢失）。"""
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if pub.get_subscription_count() > 0:
            return True
        rclpy.spin_once(node, timeout_sec=0.05)
    return False


def _publish_reliable(pub, msg, node: Node, *, repeats: int = 3, interval: float = 0.1) -> None:
    """多次发布并 spin，提高 DDS 送达率。"""
    for i in range(repeats):
        pub.publish(msg)
        rclpy.spin_once(node, timeout_sec=0.05)
        if i + 1 < repeats:
            time.sleep(interval)


def _wait_for_publish(node: Node, duration: float = 0.0) -> None:
    """goto 模式等待插值完成。"""
    if duration > 0.0:
        time.sleep(duration + 0.3)
    else:
        time.sleep(0.2)
    rclpy.spin_once(node, timeout_sec=0.1)


def main() -> None:
    parser = argparse.ArgumentParser(description="真机 TCP/关节 → RViz 仿真")
    parser.add_argument("--ip", default="10.192.1.2")
    parser.add_argument("--port", type=int, default=5000)
    parser.add_argument("--accid", default="DACH_TRON2A_130")
    parser.add_argument("--timeout", type=float, default=8.0)
    parser.add_argument("--topic", default="/tron/arm_cmd")
    parser.add_argument("--duration", type=float, default=2.0, help="tcp 模式 goto 插值秒数")
    parser.add_argument(
        "--mode",
        choices=("tcp", "joints"),
        default="joints",
        help="joints=直接发 joint_states（精确）；tcp=FK 后发 arm_cmd",
    )
    parser.add_argument("--print-only", action="store_true", help="仅打印，不发布 ROS")
    args = parser.parse_args()

    if args.print_only:
        cfg, joint_map, left_pose, right_pose = _fetch_and_compute(args)
        _print_tcp(left_pose, right_pose, joint_map)
        return

    rclpy.init()
    node = rclpy.create_node("tron_mirror_real_tcp")
    try:
        cfg, joint_map, left_pose, right_pose = _fetch_and_compute(args)
        _print_tcp(left_pose, right_pose, joint_map)

        if args.mode == "joints":
            pub = node.create_publisher(JointState, "/tron/joint_mirror", 10)
            js = JointState()
            js.header.stamp = node.get_clock().now().to_msg()
            js.name = list(cfg["joint_names"])
            js.position = [float(joint_map[n]) for n in cfg["joint_names"]]
            if not _wait_for_subscribers(pub, node):
                node.get_logger().warn("未发现 /tron/joint_mirror 订阅者，请先启动 tron_rviz_sim.launch.py")
            _publish_reliable(pub, js, node)
            _wait_for_publish(node)
            node.get_logger().info("已发布 /tron/joint_mirror（精确关节镜像）")
        else:
            pub = node.create_publisher(TronArmCmd, args.topic, 10)
            msg = TronArmCmd()
            msg.header.stamp = node.get_clock().now().to_msg()
            msg.header.frame_id = cfg["base_link"]
            msg.left_pose = left_pose
            msg.right_pose = right_pose
            msg.control_left = True
            msg.control_right = True
            msg.mode = "goto"
            msg.duration = float(args.duration)
            msg.max_joint_step = -1.0  # FK 目标可达，不限单步（否则默认 0.12rad 几乎不动）
            if not _wait_for_subscribers(pub, node):
                node.get_logger().warn(f"未发现 {args.topic} 订阅者，请先启动 tron_rviz_sim.launch.py")
            _publish_reliable(pub, msg, node)
            _wait_for_publish(node, msg.duration)
            node.get_logger().info(
                f"已发布 {args.topic} duration={args.duration}s "
                "(经仿真 IK；精确镜像请用 --mode joints)"
            )
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
