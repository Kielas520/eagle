"""G1_23 臂关节索引（与 rt/arm_sdk / xr_teleoperate 一致）。"""
from __future__ import annotations

from enum import IntEnum

# 双臂可控 DoF：左 5 + 右 5（G1D 通用版腕部仅 wrist_roll）
G1_23_ARM_DOF = 10
G1_23_ARM_DOF_PER_SIDE = 5


class G1_23_JointArmIndex(IntEnum):
    kLeftShoulderPitch = 15
    kLeftShoulderRoll = 16
    kLeftShoulderYaw = 17
    kLeftElbow = 18
    kLeftWristRoll = 19
    kRightShoulderPitch = 22
    kRightShoulderRoll = 23
    kRightShoulderYaw = 24
    kRightElbow = 25
    kRightWristRoll = 26


class G1_23_JointIndex(IntEnum):
    kLeftHipPitch = 0
    kLeftHipRoll = 1
    kLeftHipYaw = 2
    kLeftKnee = 3
    kLeftAnklePitch = 4
    kLeftAnkleRoll = 5
    kRightHipPitch = 6
    kRightHipRoll = 7
    kRightHipYaw = 8
    kRightKnee = 9
    kRightAnklePitch = 10
    kRightAnkleRoll = 11
    kWaistYaw = 12
    kWaistRollNotUsed = 13
    kWaistPitchNotUsed = 14
    kLeftShoulderPitch = 15
    kLeftShoulderRoll = 16
    kLeftShoulderYaw = 17
    kLeftElbow = 18
    kLeftWristRoll = 19
    kLeftNotUsedJoint0 = 20
    kLeftNotUsedJoint1 = 21
    kRightShoulderPitch = 22
    kRightShoulderRoll = 23
    kRightShoulderYaw = 24
    kRightElbow = 25
    kRightWristRoll = 26
    kRightNotUsedJoint0 = 27
    kRightNotUsedJoint1 = 28
    kNotUsedJoint0 = 29
    kNotUsedJoint1 = 30
    kNotUsedJoint2 = 31
    kNotUsedJoint3 = 32
    kNotUsedJoint4 = 33
    kNotUsedJoint5 = 34


G1_23_Num_Motors = 35

# 示教 home（双臂零位附近，可按现场改 tools/poses_home.json）
DEFAULT_HOME_Q = [0.0] * G1_23_ARM_DOF
