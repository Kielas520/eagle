"""G1D 电机关节索引。29 电机，双臂各 7DoF，腿无效，腰 yaw+pitch。

与官方 g1_ankle_swing_example 完全对齐：
  - 电机 0~11:   腿（G1D 无效）
  - 电机 12:     腰 yaw
  - 电机 13:     腰 roll（G1D 无效）
  - 电机 14:     腰 pitch
  - 电机 15~21:  左臂 7DoF（肩 pitch/roll/yaw + 肘 + 腕 roll/pitch/yaw）
  - 电机 22~28:  右臂 7DoF
"""

from __future__ import annotations

from enum import IntEnum

G1D_NUM_MOTORS = 29
G1D_ARM_DOF = 14
G1D_ARM_DOF_PER_SIDE = 7


class G1D_JointIndex(IntEnum):
    """G1D 全部 29 电机索引（对齐官方 enum G1DJointIndex）。"""
    # 腿：G1D 固定底座，无效。保留索引以对齐 DDS 消息
    LeftHipPitch = 0
    LeftHipRoll = 1
    LeftHipYaw = 2
    LeftKnee = 3
    LeftAnklePitch = 4
    LeftAnkleRoll = 5
    RightHipPitch = 6
    RightHipRoll = 7
    RightHipYaw = 8
    RightKnee = 9
    RightAnklePitch = 10
    RightAnkleRoll = 11

    # 腰
    WaistYaw = 12
    WaistRoll = 13        # G1D 无效
    WaistPitch = 14

    # 左臂 7DoF
    LeftShoulderPitch = 15
    LeftShoulderRoll = 16
    LeftShoulderYaw = 17
    LeftElbow = 18
    LeftWristRoll = 19
    LeftWristPitch = 20
    LeftWristYaw = 21

    # 右臂 7DoF
    RightShoulderPitch = 22
    RightShoulderRoll = 23
    RightShoulderYaw = 24
    RightElbow = 25
    RightWristRoll = 26
    RightWristPitch = 27
    RightWristYaw = 28


class G1D_JointArmIndex(IntEnum):
    """G1D 双臂可驱动关节（14DoF），用于 29 电机数组的索引映射。"""
    kLeftShoulderPitch = 15
    kLeftShoulderRoll = 16
    kLeftShoulderYaw = 17
    kLeftElbow = 18
    kLeftWristRoll = 19
    kLeftWristPitch = 20
    kLeftWristYaw = 21
    kRightShoulderPitch = 22
    kRightShoulderRoll = 23
    kRightShoulderYaw = 24
    kRightElbow = 25
    kRightWristRoll = 26
    kRightWristPitch = 27
    kRightWristYaw = 28


# IK 需要锁定的关节（G1D 固定底座，腿+腰全锁）
G1D_LOCK_JOINTS = [
    "left_hip_pitch_joint", "left_hip_roll_joint", "left_hip_yaw_joint",
    "left_knee_joint", "left_ankle_pitch_joint", "left_ankle_roll_joint",
    "right_hip_pitch_joint", "right_hip_roll_joint", "right_hip_yaw_joint",
    "right_knee_joint", "right_ankle_pitch_joint", "right_ankle_roll_joint",
    "waist_yaw_joint",
    "waist_roll_joint",    # G1D 无效
    "waist_pitch_joint",
]

# G1D 官方 Kp/Kd（对齐 g1_ankle_swing_example）
G1D_KP_ARM = 40.0
G1D_KD_ARM = 1.0
G1D_KP_WAIST = 60.0
G1D_KD_WAIST = 1.0

# 腿/腰锁定（不参与运动但必须锁住当前位）
G1D_KP_LOCK = 300.0
G1D_KD_LOCK = 3.0

# 默认 home（G1D 自然下垂：肘微弯，约 1.37rad ≈ 78°）
DEFAULT_HOME_Q = [
    0.0, 0.0, 0.0, 1.37, 0.0, 0.0, 0.0,   # 左臂
    0.0, 0.0, 0.0, 1.37, 0.0, 0.0, 0.0,   # 右臂
]
