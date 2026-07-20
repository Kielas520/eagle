# 本地调试指南

> 不需要连接机器人即可验证的全部内容。所有命令在 `~/eagle/Unload/` 下执行。

---

## 前置条件

```bash
cd ~/eagle/Unload
```

以下标记说明：

| 标记 | 含义 |
|------|------|
| ⚡ | 0 依赖，立刻能跑 |
| 🧠 | 需要 conda lerobot（Pinocchio + CasADi） |
| 🖥️ | 需要图形界面（DISPLAY） |

---

## 一、包导入验证 ⚡

验证整个包结构没有 import 错误：

```bash
# 接口层
python -c "from src.robot.interface import ArmController, HandController; print('OK')"
python -c "from src.ik.interface import IKSolver; print('OK')"

# 实现层
python -c "from src.robot.core import G1Arm, Dex3Hand, G1MujocoViz; print('OK')"
python -c "from src.ik.core import G1ArmIK; print('OK')"

# Mock 层
python -c "from src.robot.test.mock import MockArm, MockHand; print('OK')"
python -c "from src.ik.test.mock import MockIK; print('OK')"

# 工具
python -c "from src.robot.core.joints import G1_23_ARM_DOF; print(G1_23_ARM_DOF)"
python -c "from src.robot.core.log import info; info('OK')"
```

全部 OK = 包结构正确。

---

## 二、接口行为测试 ⚡

验证 Mock 实现的接口契约正确：

```bash
python -c "
from src.robot.test.mock import MockArm, MockHand
from src.robot.interface import ArmController, HandController

arm = MockArm()
assert isinstance(arm, ArmController)
assert arm.go_home()
assert arm.movej([0.1]*10)
assert arm.movep(right_xyz=[0.3, -0.15, 0.8])
assert arm.fk() is not None
q = arm.get_q()
assert len(q) == 10

hand = MockHand()
assert isinstance(hand, HandController)
hand.open()
hand.grasp_box()
lq, rq = hand.get_state()
assert lq.shape == (7,) and rq.shape == (7,)

print('全部接口验证通过')
"
```

---

## 三、端到端 smoke 测试 ⚡

跑完整的上层流程（Mock 替身替代真机）：

```bash
python tests/test_smoke.py
```

预期输出：

```
✓ test_arm_interface 通过
✓ test_hand_interface 通过
✓ test_smoke_dry_run 通过
✓ test_smoke_arm_only 通过
全部测试通过 ✓
```

如果某一步挂了，从日志可以直接看出是 movej、movep 还是 hand 的问题。

---

## 四、进程监听测试 ⚡

以真实用户方式启动 app 进程，验证 stdout 输出：

```bash
python tests/monitor.py
```

预期输出：

```
✓ test_smoke_runs 通过
✓ test_sim_ik_runs 通过
全部测试通过 ✓
```

两个测试分别验证 `app/smoke_arm_hand.py` 和 `app/sim_ik_smoke.py` 的进程退出码和输出。

---

## 五、app smoke 干跑 ⚡

直接跑入口脚本，看打印的计划：

```bash
python app/smoke_arm_hand.py
```

预期输出（截取）：

```
[mock arm] 已就绪（无硬件）
=== 1) go_home ===
[cmd] movej t=1.5s L=[0.0,0.0,...] R=[-0.4,0.0,...]
=== 2) dex3 open ===
...
=== DONE ===
```

如果只关心步骤顺序：这是最快的验证方式。

---

## 六、IK + MuJoCo 可视化 🧠 🖥️

在仿真窗口里看机械臂运动：

```bash
conda activate lerobot && source env.sh
python app/sim_ik_smoke.py --viz
```

弹出一个 MuJoCo 窗口，能看到 G1 模型的双臂从 home 位前伸 5cm 再回 home。

```bash
# 无显示器时只看控制台日志
python app/sim_ik_smoke.py
```

预期输出：

```
FK home L=[0.xxx, 0.xxx, ...] R=[0.xxx, -0.xxx, ...]
目标右臂 xyz=[0.xxx, -0.xxx, 0.xxx]
FK after L=[...] R=[...]
```

常见失败：

| 现象 | 原因 | 解决 |
|------|------|------|
| `Pinocchio IK 未加载` | 不在 conda lerobot 环境 | `conda activate lerobot && source env.sh` |
| `无法打开 viewer` | 无 DISPLAY | 去掉 `--viz` 参数 |
| `G1_23 URDF 未找到` | data_collection 未克隆 | 检查 `DATA_COLLECTION_ROOT` 环境变量 |

---

## 七、配置加载验证 ⚡

```bash
python -c "
from src.robot.config import load_defaults
cfg = load_defaults()
print(f'臂 DoF: {cfg[\"robot\"][\"arm\"][\"dof\"]}')
print(f'home_q: {cfg[\"robot\"][\"arm\"][\"home_q\"]}')
print(f'工作空间: {cfg[\"robot\"][\"arm\"][\"workspace\"]}')
print(f'手 grasp_q: {cfg[\"robot\"][\"hand\"][\"grasp_q\"]}')
"
```

验证默认配置结构正确。

---

## 八、位姿文件验证 ⚡

```bash
# 检查 home 位姿文件格式
python -c "
import json
with open('tools/teach/poses_home.json') as f:
    p = json.load(f)
assert 'home_q' in p
assert len(p['home_q']) == 10
print('poses_home.json OK')
"

# 检查示教点库格式
python -c "
import json
with open('tools/teach/unload_poses.json') as f:
    p = json.load(f)
assert p['schema'] == 'unload_g1d_poses_v1'
assert 'poses' in p
print(f'unload_poses.json OK ({len(p[\"poses\"])} 个示教点)')
"
```

---

## 九、pyproject.toml 验证 ⚡

```bash
# 检查可编辑安装（不需要 root）
pip install -e . --dry-run 2>&1 | head -5 || echo "pip 未安装但不影响使用"
```

不装也没关系——所有 import 走的是 PYTHONPATH（`source env.sh`）。

---

## 调试流程速查

```
改了 src/robot/core/arm.py？
  → python -c "from src.robot.core import G1Arm; print('import OK')"
  → python tests/test_smoke.py

改了 src/ik/core/g1_ik.py？
  → python -c "from src.ik.core import G1ArmIK; print('import OK')"
  → conda activate lerobot && python app/sim_ik_smoke.py

改了 app/smoke_arm_hand.py？
  → python app/smoke_arm_hand.py
  → python tests/monitor.py

改了 src/robot/interface/ 的 Protocol？
  → python tests/test_smoke.py
  （如果 isinstance 检查失败，检查是否加了 @runtime_checkable）

新增了文件？
  → python tests/test_smoke.py   # 全链路测试
  → python tests/monitor.py       # 进程级测试
```

---

## 当前不能本地调试的

| 功能 | 原因 | 需要什么 |
|------|------|---------|
| `_RealArmSdk` real 模式 | 需要 DDS 通信 | 连上 G1 真机 + 网卡 |
| `Dex3Hand` real 模式 | 需要 DDS 通信 | 同上 |
| `read_joints.py` | 订阅 `rt/lowstate` | 同上 |
| `teach_passive.py` | 发 `rt/lowcmd` | 同上 |
| `check_g1_connection.sh` | 订阅 `rt/lowstate` | 同上 |
| 力控抓取 | Dex3 未配置力矩反馈 | 真机 + 标定夹持力 |
| 手眼标定 | 需要 Kinect | 相机 + 标定板 |

除了这几项，剩下的全部可以在本地调。
