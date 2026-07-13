#!/usr/bin/env python3
"""TRON2 手眼标定采集：继承 handeye_calibration_node，采样时合并打印话题原始值。

每次 Enter 后等价于同时执行:
  ros2 topic echo /aruco_single/pose --once
  ros2 topic echo /end_pose --once
并额外标注送入 calibrateHandEye 的 robot_inv / marker（eye_to_hand 约定）。
"""

from __future__ import annotations

import math
import sys

import numpy as np
import rclpy
import tf_transformations as tf_trans
from geometry_msgs.msg import Pose, PoseStamped

from handeye_calibration.calibration_node import (
    HandEyeCalibrationNode,
    PoseMatrix,
    clear_input_buffer,
    wait_for_message,
)


def _fmt_xyz(pos) -> str:
    return "[%.6f, %.6f, %.6f]" % (pos.x, pos.y, pos.z)


def _fmt_quat(ori) -> str:
    return "[%.6f, %.6f, %.6f, %.6f]" % (ori.x, ori.y, ori.z, ori.w)


def _fmt_rpy(ori) -> str:
    roll, pitch, yaw = tf_trans.euler_from_quaternion([ori.x, ori.y, ori.z, ori.w])
    return "[%.4f, %.4f, %.4f] rad  (roll pitch yaw)" % (roll, pitch, yaw)


def _print_pose_stamped_block(topic: str, stamped: PoseStamped) -> None:
    print("=== %s ===" % topic)
    print("header:")
    print("  stamp:")
    print("    sec: %d" % stamped.header.stamp.sec)
    print("    nanosec: %d" % stamped.header.stamp.nanosec)
    print("  frame_id: %s" % stamped.header.frame_id)
    print("pose:")
    print("  position:")
    print("    x: %.6f" % stamped.pose.position.x)
    print("    y: %.6f" % stamped.pose.position.y)
    print("    z: %.6f" % stamped.pose.position.z)
    print("  orientation:")
    print("    x: %.6f" % stamped.pose.orientation.x)
    print("    y: %.6f" % stamped.pose.orientation.y)
    print("    z: %.6f" % stamped.pose.orientation.z)
    print("    w: %.6f" % stamped.pose.orientation.w)


def _inv_translation(stamped: PoseStamped) -> list[float]:
    q = [
        stamped.pose.orientation.x,
        stamped.pose.orientation.y,
        stamped.pose.orientation.z,
        stamped.pose.orientation.w,
    ]
    T = tf_trans.quaternion_matrix(q)
    T[:3, 3] = [
        stamped.pose.position.x,
        stamped.pose.position.y,
        stamped.pose.position.z,
    ]
    return list(np.linalg.inv(T)[:3, 3])


def _print_fused_sample(
    sample_idx: int,
    marker_stamped: PoseStamped,
    robot_stamped: PoseStamped,
    robot_cal: PoseMatrix,
    marker_cal: PoseMatrix,
    robot_topic: str,
    marker_topic: str,
) -> None:
    print("--- sample %d (fused --once) ---" % sample_idx)
    _print_pose_stamped_block(robot_topic, robot_stamped)
    print("")
    _print_pose_stamped_block(marker_topic, marker_stamped)
    print("")
    print("summary:")
    print("  %s  xyz=%s  rpy=%s" % (
        robot_topic, _fmt_xyz(robot_stamped.pose.position), _fmt_rpy(robot_stamped.pose.orientation)))
    print("  %s  xyz=%s  rpy=%s" % (
        marker_topic, _fmt_xyz(marker_stamped.pose.position), _fmt_rpy(marker_stamped.pose.orientation)))
    print("  solver robot_inv xyz=%s  (calibrateHandEye 实际输入)" % list(robot_cal.translation_matrix))
    print("  check inv(%s) xyz=%s" % (robot_topic, _inv_translation(robot_stamped)))
    print("  solver marker    xyz=%s  (target2cam)" % list(marker_cal.translation_matrix))


class TronHandeyeCalibrationNode(HandEyeCalibrationNode):
    """TRON2 手眼标定：采样时打印 /end_pose + /aruco_single/pose 融合 echo。"""

    def __init__(self) -> None:
        super().__init__()
        self._rtde_warned = False

    def subscribe_message(self):
        timeout_sec = 30.0
        sys.stdout.write("wait marker data... ")
        sys.stdout.flush()
        try:
            marker_pose_raw = wait_for_message(self, PoseStamped, self.marker_topic, timeout_sec)
        except TimeoutError as e:
            self.get_logger().error(str(e))
            raise
        sys.stdout.write("[ok]\n")

        sys.stdout.write("wait robot data... ")
        sys.stdout.flush()
        robot_stamped = None
        try:
            if self.robot_use_pose_stamped:
                robot_stamped = wait_for_message(self, PoseStamped, self.robot_topic, timeout_sec)
                robot_pose = robot_stamped.pose
            else:
                robot_pose = wait_for_message(self, Pose, self.robot_topic, timeout_sec)
                robot_stamped = PoseStamped()
                robot_stamped.header.frame_id = "base_Link"
                robot_stamped.header.stamp = self.get_clock().now().to_msg()
                robot_stamped.pose = robot_pose
        except TimeoutError as e:
            self.get_logger().error(str(e))
            raise
        sys.stdout.write("[ok]\n")
        return marker_pose_raw, robot_stamped, robot_pose

    def get_poses(self):
        count = 1
        while True:
            print("\n------- collection %d ------" % count)
            if count == 1:
                menu_str = "input (Enter-collect):"
            elif count <= self.min_num:
                menu_str = "input (Enter-collect, d-undo):"
            else:
                menu_str = "input (Enter-collect, d-undo, q-calculate):"
            try:
                clear_input_buffer()
                user_input = input(menu_str + " ")
                if user_input == "":
                    sample_idx = count
                    count += 1
                    marker_pose_raw, robot_stamped, robot_pose_msg = self.subscribe_message()
                    robot_pose = PoseMatrix(robot_pose_msg, True, self.mode)
                    marker_pose = PoseMatrix(marker_pose_raw.pose, False, self.mode)
                    _print_fused_sample(
                        sample_idx,
                        marker_pose_raw,
                        robot_stamped,
                        robot_pose,
                        marker_pose,
                        self.robot_topic,
                        self.marker_topic,
                    )
                    self.robot_poses.append(robot_pose)
                    self.marker_poses.append(marker_pose)

                    q = None
                    try:
                        import rtde_receive

                        recv = rtde_receive.RTDEReceiveInterface(self.robot_ip)
                        q = recv.getActualQ()
                        recv.disconnect()
                    except Exception as e:
                        if not self._rtde_warned:
                            self.get_logger().info(
                                "TRON2 无 RTDE，跳过关节角 CSV（不影响标定）: %s" % e
                            )
                            self._rtde_warned = True

                    if q is not None and len(q) >= 6:
                        q_deg = [math.degrees(v) for v in q[:6]]
                        q_rad = [float(v) for v in q[:6]]
                        print("joint angles (RTDE):")
                        print(f"    shoulder_pan:  {q_deg[0]:8.2f}°   ({q_rad[0]:.4f} rad)")
                        print(f"    shoulder_lift: {q_deg[1]:8.2f}°   ({q_rad[1]:.4f} rad)")
                        print(f"    elbow:         {q_deg[2]:8.2f}°   ({q_rad[2]:.4f} rad)")
                        print(f"    wrist_1:       {q_deg[3]:8.2f}°   ({q_rad[3]:.4f} rad)")
                        print(f"    wrist_2:       {q_deg[4]:8.2f}°   ({q_rad[4]:.4f} rad)")
                        print(f"    wrist_3:       {q_deg[5]:8.2f}°   ({q_rad[5]:.4f} rad)")
                        self.joint_angles_list.append({"rad": q_rad, "deg": q_deg})
                    else:
                        self.joint_angles_list.append({"rad": [], "deg": []})
                elif count > 1 and user_input == "d":
                    count -= 1
                    self.robot_poses.pop()
                    self.marker_poses.pop()
                    if self.joint_angles_list:
                        self.joint_angles_list.pop()
                elif user_input == "c":
                    print("exit")
                    sys.exit(0)
                elif count > self.min_num and user_input == "q":
                    print("computing calibration result")
                    break
                else:
                    print("invalid input")
            except Exception:
                print("\nexception or interrupted")
                sys.exit(-1)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = TronHandeyeCalibrationNode()
    try:
        node.run()
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
