"""端到端测试：mock 模式下跑完整 smoke 流程。"""
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from src.robot.test.mock import MockArm, MockHand
from src.robot.interface import ArmController, HandController
from src.robot.core.joints import G1D_ARM_DOF
from app.smoke_arm_hand import run_smoke

_HOME = [0.0] * G1D_ARM_DOF
_RAISE = [0.0]*7 + [-0.4, 0.0, 0.0, 0.6, 0.0, 0.0, 0.0]


def test_smoke_dry_run():
    arm = MockArm()
    hand = MockHand(hand="right")
    try:
        run_smoke(arm, hand, duration_s=1.0, home_q=_HOME, raise_q=_RAISE)
        print("✓ test_smoke_dry_run 通过")
    except Exception as e:
        raise AssertionError(f"smoke 失败: {e}") from e


def test_smoke_arm_only():
    arm = MockArm()
    try:
        run_smoke(arm, None, duration_s=1.0, home_q=_HOME, raise_q=_RAISE)
        print("✓ test_smoke_arm_only 通过")
    except Exception as e:
        raise AssertionError(f"smoke 失败: {e}") from e


def test_arm_interface():
    arm = MockArm()
    assert isinstance(arm, ArmController)
    q = arm.get_q()
    assert len(q) == G1D_ARM_DOF
    assert arm.go_home()
    assert arm.movej([0.2] * G1D_ARM_DOF)
    assert arm.movep(right_xyz=[0.3, -0.15, 0.8])
    fk = arm.fk()
    assert fk is not None and "left" in fk and "right" in fk
    print("✓ test_arm_interface 通过")


def test_hand_interface():
    hand = MockHand()
    assert isinstance(hand, HandController)
    lq, rq = hand.get_state()
    assert lq.shape == (7,) and rq.shape == (7,)
    hand.open()
    hand.grasp_box()
    hand.release()
    print("✓ test_hand_interface 通过")


if __name__ == "__main__":
    test_arm_interface()
    test_hand_interface()
    test_smoke_dry_run()
    test_smoke_arm_only()
    print("\n全部测试通过 ✓")
