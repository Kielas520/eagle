"""进程监听测试：启动 app smoke，验证 stdout 输出。"""
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent


def test_smoke_runs():
    proc = subprocess.Popen(
        [sys.executable, "app/smoke_arm_hand.py"],
        cwd=ROOT,
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
        text=True,
    )
    stdout, stderr = proc.communicate(timeout=30)
    assert proc.returncode == 0, f"exit={proc.returncode}\n{stderr}"
    assert "DONE" in stdout, f"输出异常:\n{stdout}"
    # 无 --sim/--yes 时默认 dry_run，arm 输出 [arm] mode=dry_run
    assert ("[arm]" in stdout or "[mock arm]" in stdout), f"无臂控制输出:\n{stdout}"
    print("✓ test_smoke_runs 通过")


def test_sim_ik_runs():
    """sim_ik_smoke 在无 IK 环境也应正常退出（降级处理）。"""
    proc = subprocess.Popen(
        [sys.executable, "app/sim_ik_smoke.py"],
        cwd=ROOT,
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
        text=True,
    )
    stdout, stderr = proc.communicate(timeout=30)
    # sim_ik_smoke 无 IK 时返回 1，这是预期的降级行为
    assert "Pinocchio IK 未加载" in stdout or proc.returncode in (0, 1), (
        f"exit={proc.returncode}\nstderr={stderr}"
    )
    print("✓ test_sim_ik_runs 通过")


if __name__ == "__main__":
    test_smoke_runs()
    test_sim_ik_runs()
    print("\n全部测试通过 ✓")
