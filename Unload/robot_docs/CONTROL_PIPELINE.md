# 机器人运动控制完整链路

> 从 `moveP(xyz)` 到电机线圈通电。每一环节的物理意义、数学原理、代码位置都在这。

---

## 全景

你说"手去 xyz=0.36, -0.15, 0.10"，机器人的手臂在两秒内平滑到达。这背后经过了 6 个环节：

```
moveP(xyz) → IK 求解 → moveJ 插值 → DDS 消息 → PD 前馈 → 电流闭环 → 电机转
    ↑          ↑          ↑          ↑         ↑         ↑        ↑
  你写的     优化器     100 步     250Hz     驱动器     驱动器   物理
  应用代码   Ipopt     lerp      LowCmd_    固件      固件     转子
```

下面从头到尾走一遍。

---

## 一、moveP：你只给了一个 xyz

你在上层代码里写：

```python
arm.movep(right_xyz=[0.36, -0.15, 0.10], duration_s=2.0)
```

这行代码的完整执行路径在 [src/robot/core/arm.py](src/robot/core/arm.py#L188-L253) 的 `G1Arm.movep()` 方法里。它做了 6 件事：

**1) 读当前左手 FK，保持它不动**

```python
fk0 = self._ik.fk(self.get_q())
left_T = fk0["left"]["T"]          # 左手 4×4 位姿矩阵，保持原位
```

你只想动右手，所以左手目标 = 左手当前位置。`keep_other=True` 就是这个意思。

**2) 把 xyz 变成 4×4 矩阵**

```python
right_T = pose_to_T(right_xyz, quat_xyzw)
```

`pose_to_T` 在 [src/ik/core/g1_ik.py](src/ik/core/g1_ik.py#L308-L324) 里。xyz 决定矩阵的平移部分，quat 决定旋转部分。你不给 quat 时默认是 `[0, 0, 0, 1]`，代表不旋转——保持末端当前姿态，只平移到目标位置。

**3) 工作空间检查**

```python
if not self._in_workspace(right_T[:3, 3]):
    return False                    # 太远了，拒绝执行
```

默认工作空间盒：x=[0, 0.70], y=[-0.60, 0.60], z=[0.0, 1.30]。这是基座坐标系下的硬边界。超界直接 abort，不送 IK。

**4) IK 求解**

```python
ok, q_sol, tau, info = self._ik.solve(left_T=left_T, right_T=right_T, q_init=self.get_q())
```

这是整个链路最核心的计算——把 "手要在这" 变成 "每个关节转多少度"。IK 怎么算的在第二章详述。

**5) 如果求解失败，降级**

```python
if not ok:
    log.error(f"movep abort: {info.get('reason')}")
    return False
```

IK 不是公式，是优化搜索——目标太远、姿态太扭、初始值不好，都可能不收敛。每次 movep 都要检查返回值。

**6) 将关节角交给 moveJ 执行**

```python
return self.movej(q_sol, duration_s=duration_s, tauff=tau)
```

moveP 本质上就是 IK + moveJ。IK 算出 q 和 tau，剩下的插值、限速、发 DDS 全是 moveJ 的事。

---

## 二、IK 求解：xyz 怎么变成 10 个关节角

IK 的实现在 [src/ik/core/g1_ik.py](src/ik/core/g1_ik.py) 的 `G1ArmIK.solve()` 方法里。它不是一个公式计算——它是一个优化搜索问题。

### 2.1 为什么 IK 不能直接用公式算

FK（正运动学）是确定性计算：给定每个关节的角度，沿着关节链一层层乘旋转矩阵，就能算出末端在空间中的 xyz。这是一条从关节空间到笛卡尔空间的单行道。

IK 是反向走——给定末端的 xyz，反推每个关节应该转多少。问题是同一个末端位置对应无穷多种关节姿态。比如你要手去桌子上的某个点，你可以肘抬高、也可以肘放低，都能到。所以 IK 不是解方程，而是**在无穷多种可能里找最优的那个**。

### 2.2 第一步：加载 URDF，锁定不需要的关节

```python
# 从 URDF 文件加载 G1 完整模型
robot = pin.RobotWrapper.BuildFromURDF("g1_body23.urdf")

# 锁住腿和腰——下料任务只需要双臂动
reduced_robot = robot.buildReducedRobot(
    list_of_joints_to_lock=[
        "left_hip_pitch_joint",    # 左腿 6 个关节
        "left_hip_roll_joint",
        ...
        "right_ankle_roll_joint",  # 右腿 6 个关节
        "waist_yaw_joint",         # 腰关节
    ],
    reference_configuration=np.zeros(robot.model.nq),
)
```

URDF 文件（`tools/assets/g1/g1_body23.urdf`）描述了机器人的完整结构：每个连杆的长度和质量、每个关节的类型和旋转轴、父子关系（肩→上臂→肘→前臂→腕→手）。加载后模型有全身的自由度（23 个），锁住腿和腰后 `reduced_robot` 只剩 10 个——恰好是双臂。

**这个 reduced_robot 就是 IK 的全部运动学知识。** 没有它，IK 不知道机器人有多长、关节往哪转。

### 2.3 第二步：定义"手在哪"

TCP 不是腕关节，它向 X 方向偏移了 20cm（手指的长度）：

```python
reduced_robot.model.addFrame(
    pin.Frame(
        "L_ee",                                              # 左手末端
        reduced_robot.model.getJointId("left_wrist_roll_joint"),  # 挂在左腕上
        pin.SE3(np.eye(3), np.array([ee_offset_m, 0.0, 0.0])),    # 向 X 偏 20cm
        pin.FrameType.OP_FRAME,
    )
)
# 右手同理
```

### 2.4 第三步：建立优化问题

用 CasADi 建立一个符号优化问题：

```python
# 变量
self.var_q    = 10 个关节角（待求解）
self.var_q_last = 上一帧的关节角（用于平滑）
self.param_tf_l = 左手目标 4×4 矩阵（输入）
self.param_tf_r = 右手目标 4×4 矩阵（输入）

# 代价函数 = 四个部分加在一起
t_cost  = casadi.sumsqr(translational_error)   # 位置误差：左右手的 xyz 离目标多远
r_cost  = casadi.sumsqr(rotational_error)      # 姿态误差：左右手的朝向偏了多少
reg     = casadi.sumsqr(self.var_q)           # 正则化：关节角不要太大
smooth  = casadi.sumsqr(self.var_q - self.var_q_last)  # 平滑：不要偏离上一帧太远

self.opti.minimize(50 * t_cost + 0.5 * r_cost + 0.02 * reg + 0.1 * smooth)
```

四个权重各有含义：

| 项 | 权重 | 物理意义 |
|----|------|---------|
| 位置误差 | 50 | 最重要——手必须在目标 xyz |
| 姿态误差 | 0.5 | 也重要但不如位置——抓盒子对姿态容忍度高 |
| 正则化 | 0.02 | 不要让关节角太大，防止跑到奇异构型 |
| 平滑 | 0.1 | 不要偏离上一帧太远，防止跳变 |

这四个权重画出的"代价地形"就像一口碗——代价最低点就是最优解。Ipopt 的任务就是从当前位置沿着碗壁往最低点滑。

**约束：**

```python
self.opti.subject_to(
    self.opti.bounded(
        reduced_robot.model.lowerPositionLimit,   # URDF 里的下限
        self.var_q,
        reduced_robot.model.upperPositionLimit,   # URDF 里的上限
    )
)
```

关节不能超出机械极限，这是硬约束。

### 2.5 第四步：Ipopt 求解

```python
self.opti.set_initial(self.var_q, q_init)          # 从当前位置开始搜索
self.opti.set_value(self.param_tf_l, left_T)       # 左手目标
self.opti.set_value(self.param_tf_r, right_T)      # 右手目标
self.opti.set_value(self.var_q_last, q_init)       # 平滑项参考值

self.opti.solve()                                   # 运行 Ipopt
sol_q = self.opti.value(self.var_q)                # 取出最优 q
```

Ipopt 不做随机尝试，它每一轮都计算代价函数的梯度——"哪个方向的关节角调整能让代价降得最快"——然后沿着最陡的下降方向走一步，重复直到代价函数变化小于 1e-4 或者超过 50 次迭代。这就是数值优化：在代价地形上滚球，球每次都往最陡的下坡方向滚，最终停在最低点。

**为什么要从 q_init 开始？** 因为 IK 有多个解——同一个手位对应无穷多种关节姿态。从上一帧的实际关节角开始搜索，可以收敛到最近的那个解，避免出现大幅跳变（比如手从 A 到 B，关节角却翻了一圈）。

### 2.6 第五步：平滑滤波

```python
self.smooth_filter.add_data(sol_q)
sol_q = self.smooth_filter.filtered_data
# filter = 0.4*q_new + 0.3*q_prev + 0.2*q_prev2 + 0.1*q_prev3
```

对求解出来的关节角做加权移动平均。Ipopt 每一帧的输出会有微小的数值抖动，平滑滤波消除这种高频噪声。最新帧权重最高（0.4），越老越低，这样既能去噪又不会太滞后。

### 2.7 第六步：FK 验证

算出来的关节角到底对不对？用 FK 正向验证：

```python
fk1 = self.fk(sol_q)
pos_err_l = |fk1["left"]["xyz"] - target_left_xyz|     # 左手距离目标多远
pos_err_r = |fk1["right"]["xyz"] - target_right_xyz|   # 右手距离目标多远
rot_err_l = 姿态误差（旋转矩阵的差异转成角度）
rot_err_r = 姿态误差

ok = (converged and
      pos_err_l <= 0.02 and  # 左手 < 2cm，可接受
      pos_err_r <= 0.02 and  # 右手 < 2cm，可接受
      rot_err_l <= 0.25 and  # 左手姿态 < 0.25 rad
      rot_err_r <= 0.25)     # 右手姿态 < 0.25 rad
```

验证逻辑：给 Ipopt 算出来的关节角 → 跑一遍 FK → 看手实际在哪 → 跟目标比差多少。误差在阈值内才算成功。

### 2.8 第七步：RNEA 算力矩补偿

```python
tau = pin.rnea(
    reduced_robot.model,
    sol_q,                                          # 求解出的关节位置
    np.zeros(reduced_robot.model.nv),               # dq = 0（慢速运动）
    np.zeros(reduced_robot.model.nv),               # ddq = 0（慢速运动）
)
```

RNEA (Recursive Newton-Euler Algorithm) 做的是：

- 正向传播（基座→手）：根据 q, dq, ddq 算出每个连杆在空间中的速度、加速度
- 反向传播（手→基座）：从手往回推，每个连杆多重、受什么力（重力+惯性+科氏力）、需要关节出多大的力矩

由于我们传了 dq=0, ddq=0，RNEA 实际只算了重力补偿——手臂在当前姿态下，每个关节需要出多少力矩来对抗重力。下料场景运动慢（2~3 秒一个动作），惯性力和科氏力很小，只有重力是大头，所以只算重力就够了。

### 2.9 IK 总结

```
IK 不是公式，是搜索。

输入:  左手目标 4×4、右手目标 4×4、当前关节角 q_init
过程:  加载 URDF → 锁住腿和腰 → 定义代价函数（位置+姿态+正则+平滑）→ 
       Ipopt 沿梯度迭代搜索最优 q → 平滑滤波 → FK 验证
输出:  q（10 个关节角）、tau（10 个重力补偿力矩）、ok/error info
```

---

## 三、moveJ：关节角怎么变成路径点

IK 算出了目标关节角 q_target，但你不能在 t=0 时刻直接把目标从当前位置跳到 q_target——电机会剧烈抖动甚至过流保护。你需要**插值**——把一个大位移拆成很多小步。

moveJ 的实现在 [src/robot/core/arm.py](src/robot/core/arm.py#L111-L181) 的 `G1Arm.movej()` 方法里。

### 3.1 lerp：线性插值

```python
steps = int(duration_s / dt)     # 2.0s ÷ 0.02s = 100 步

for i in range(1, steps + 1):
    a = i / steps                # 0.01, 0.02, ..., 1.0（归一化进度）
    q = lerp(q_now, q_target, a)
    # q = q_now + (q_target - q_now) × a
```

100 个中间点不是预先录好的——每一步实时根据 `q_now` 和 `q_target` 计算出来。`a=0` 是当前，`a=0.5` 是中间，`a=1.0` 是终点。

### 3.2 为什么 100 步比 10 步更丝滑

你的直觉是正确的：插值点越多，运动越平滑。

```
10 步:
速度 ↑         每个台阶是一次速度跳变
     │   ███
     │ ███ ███        ← 电机感受到"咔咔咔"的冲击
     │█       ██
     └────────────→

100 步:
速度 ↑              台阶极细，近似连续
     │    ╱╲
     │  ╱╱  ╲╲         ← 电机几乎感受不到跳变
     │╱      ╲╲__
     └────────────→
```

跳变频率更高但每次跳得更小，驱动器内部的 D 阻尼有足够时间响应，不会震荡。步数上限是控制频率（dt 最小 4ms = 250Hz）。

### 3.3 速度限幅

```python
def _clip(self, target_q):
    delta = target_q - current
    scale = max(|delta|) / (velocity_limit × dt)
    if scale > 1.0:
        return current + delta / scale    # 降速到安全范围
    return target_q
```

防止目标突变导致电机以危险速度猛冲。如果这次要转的角度太大，就按最大允许速度切成更小的步。

### 3.4 三种模式

```python
if self.mode == "dry_run":     # 只打印最终 q，不插值，不发 DDS
    self._q = q_tgt.copy()
    return True

if self.mode == "sim":         # 内存插值 + MuJoCo 可视化同步
    for step in lerp_loop:
        self._viz.set_arm_q(q)  # 刷新 MuJoCo 窗口

if self.mode == "real":        # 真机 DDS 发布
    for step in lerp_loop:
        self._real.set_target(q, tau)  # 更新目标 → 后台 250Hz 线程自动发
```

三种模式走同一个插值循环，但出口不同。sim 出口是 MuJoCo，real 出口是 DDS。这就是 sim2real 的工程实现——同一段逻辑，换个出口就换种验证方式。

---

## 四、DDS 消息：插值点怎么发出去

`_RealArmSdk` 类在 [src/robot/core/arm.py](src/robot/core/arm.py#L298-L419) 里，它是我们自研驱动的心脏。

### 4.1 从 10DoF 到 35 电机的映射

G1 有 35 个电机，但你要控的只有 10 个（左臂 5 + 右臂 5）：

```
电机 0~11:  双腿（锁住不动）       kp=300, kd=3
电机 12~14: 腰（锁住不动）          kp=300, kd=3
电机 15~19: 左臂（你要控的）        kp=80, kd=3
电机 20~21: 保留                   kp=80, kd=3
电机 22~26: 右臂（你要控的）        kp=80, kd=3
电机 27~28: 保留                   kp=80, kd=3
电机 29:    使能位（1=我在控，0=释放）
电机 30~34: 保留
```

在 [src/robot/core/joints.py](src/robot/core/joints.py) 定义了 `G1_23_JointArmIndex` 枚举，把 10DoF 映射到 35 电机数组的对应索引。

### 4.2 初始化（只做一次）

```python
# 订阅低状态：读到所有 35 个电机的当前角度和速度
self.lowstate_subscriber = ChannelSubscriber("rt/lowstate", LowState_)
self.lowstate_subscriber.Init()

# 创建发布者：往 rt/arm_sdk 发控制指令
self.lowcmd_publisher = ChannelPublisher("rt/arm_sdk", LowCmd_)
self.lowcmd_publisher.Init()

# 给每个电机设置 kp/kd/mode
for jid in 全部 35 个电机:
    self.msg.motor_cmd[jid].mode = 1          # 1=位置控制模式
    if jid 是手臂电机:
        self.msg.motor_cmd[jid].kp = 80.0      # 刚度：适中
        self.msg.motor_cmd[jid].kd = 3.0       # 阻尼：适中
    elif jid 是腿/腰:
        self.msg.motor_cmd[jid].kp = 300.0     # 刚度：锁死
        self.msg.motor_cmd[jid].kd = 3.0
    self.msg.motor_cmd[jid].q = 当前编码器读数  # 初始化为当前位置，防止跳变

# 腕部更软（挂着 Dex3 手，有重量，太硬会抖）
self.msg.motor_cmd[左腕].kp = 40.0
self.msg.motor_cmd[左腕].kd = 1.5
self.msg.motor_cmd[右腕].kp = 40.0
self.msg.motor_cmd[右腕].kd = 1.5
```

### 4.3 每 4ms 发一帧（250Hz 发布线程）

```python
def _publish_loop(self):
    while self._running:
        with self._lock:
            q_tgt = self.q_target.copy()        # 取上层给的最新目标
            tau = self.tau_target.copy()

        q_cmd = self._clip(q_tgt)               # 速度限幅

        # 把 10DoF 填到 35 电机数组
        for idx, jid in enumerate(G1_23_JointArmIndex):
            self.msg.motor_cmd[jid].q   = q_cmd[idx]     # 目标角度
            self.msg.motor_cmd[jid].dq  = 0.0            # 位置模式固定 0
            self.msg.motor_cmd[jid].tau = tau[idx]       # 前馈力矩（RNEA 算的）

        # 使能位：告诉工控机"我在控，别让别人来"
        self.msg.motor_cmd[29].q = 1.0

        # CRC 校验
        self.msg.crc = CRC32(self.msg)

        # 发送到 rt/arm_sdk Topic
        self.lowcmd_publisher.Write(self.msg)

        time.sleep(0.004)  # 250Hz
```

每一帧发出去的都是一条 `LowCmd_` 消息，包含 35 个电机的完整指令结构体。250Hz 意味着每 4 毫秒更新一次目标角度——对电机驱动器来说，这就是连续平滑的信号。

---

## 五、电机驱动器内部：PD 前馈控制

电机驱动器是宇树出厂固件，跑在机器人工控机上，我们看不到源码。但工作原理是标准的伺服控制。驱动器内部跑着一个 kHz 级别的高速循环。

### 5.1 P（比例增益）：弹簧

```python
# 我们的代码里设的：
motor_cmd[15].kp = 80.0   # 单位：Nm/rad
# 每差 1 弧度，电机出力 80 Nm 往目标拉

# 驱动器内部：
error = motor_cmd[15].q - 编码器读数
P_force = 80.0 × error
```

P 像一个弹簧：离目标越远拉力越大，越近拉力越小。到了目标位置时 error=0，P 不再出力。物理直觉：你用手拉一条橡皮筋，拉得越长回弹力越大。

### 5.2 D（微分增益）：阻尼

```python
# 我们的代码里设的：
motor_cmd[15].kd = 3.0    # 单位：Nm/(rad/s)
# 每快 1 rad/s，电机出力 3 Nm 去刹车

# 驱动器内部：
current_speed = (编码器本次读数 - 上次读数) / dt
D_force = -3.0 × current_speed
```

D 像一个速度阻尼器：速度越大力越大，但方向是反向的（负号）。物理直觉：在水里出拳，慢速时水几乎不拦你，快速时水使劲往回顶。

**D 在刹车——为什么它能防止震荡：**

```
只有 P 的情况下（没有 D）:

时刻 0:   离目标 0.5，P=40 Nm 猛拉 → 加速冲
时刻 0.05: 离目标 0.2，P=16 Nm 还在拉 → 继续加速
时刻 0.10: 到达目标！P=0 → 但速度还在（之前加速了很久）→ 冲过头！
时刻 0.12: 过头了 0.1，P=8 Nm 反向拉 → 又往回冲
...震荡好几个来回才停

加上 D 之后:

时刻 0:   离目标 0.5，P=40 Nm 拉 → 加速
时刻 0.05: 离目标 0.2，P=16 Nm 还在拉 → 但此时速度已经很快（6 rad/s）
          D = -3.0 × 6 = -18 Nm 反向刹车！
          总输出 = 16 - 18 = -2 Nm（已在减速）
时刻 0.10: 平稳到达，速度接近 0 → 不冲过头
```

D 的阻尼在速度大时提前刹车——它"预见到"继续冲会过头，所以在到达之前就开始减速。

### 5.3 tau（前馈力矩）：提前给的力

```python
# 我们通过 RNEA 算出来的：
motor_cmd[15].tau = 0.1     # 单位：Nm

# 驱动器内部直接加上这个力（不经过 PD）
```

手臂悬在空中时，自重就在往下拽。如果只靠 P，error 必须一直不为零才能产生对抗重力的力——手臂会一直停在离目标差一丁点的位置（叫稳态误差）。

tau 就是提前告诉驱动器："你这个关节理论上需要出 0.1 Nm 才能克服重力。"驱动器直接以这个力矩为基础，PD 只需要微调误差。没有 tau，PD 要从零开始积累误差才能产生对抗重力的力；有了 tau，PD 的负担从"对抗全部重力"降到"修正模型误差和摩擦"。

### 5.4 三个力怎么加起来

```python
torque = kp × error  +  (-kd) × dq  +  tau
         ↑ 弹簧拉回    ↑ 阻尼刹车      ↑ 提前垫的力
         单位: Nm       单位: Nm       单位: Nm
```

kp 和 kd 不是纯数字——**它们带着单位，把角度和速度转换成了力矩**。这三项都是同一个单位 Nm，可以直接相加。

---

## 六、电流闭环：力矩怎么变成电机转动

驱动器算出了需要多少力矩，但电机不是直接吃力矩的——电机吃电流。

### 6.1 力矩 = 电流 × 转矩常数

电机内部有力矩常数 `Kt`，单位是 Nm/A（牛米每安培）：

```
target_current = target_torque / Kt
```

比如 Kt=0.1 Nm/A，需要 0.5 Nm 力矩 → 给 5A 电流。Kt 是电机出厂参数，取决于线圈匝数和磁铁强度。

### 6.2 电流闭环

```
目标电流 5A → 分流电阻测到当前 4.8A → error = 0.2A
→ 电流 PID → 调 PWM 占空比 → H 桥上桥通电 → 电流增到 5A
→ 5A 流过线圈 → 产生磁场 → 磁场推转子 → 产生 0.5 Nm 力矩 → 电机转
```

这个闭环跑在几十 kHz（比位置环快 10 倍以上）。电流环是三层闭环中最内层、最快的一层：

```
外层: 位置环 （kHz）    → 传感器：编码器 → 输出：目标力矩
中层: 速度环 （kHz）    → 传感器：编码器微分 → 输出：力矩修正
内层: 电流环 （几十kHz） → 传感器：分流电阻/霍尔 → 输出：PWM
```

三层都在驱动器固件里。我们只给最外层的四个参数（q, kp, kd, tau），剩下全是驱动器自己跑。

---

## 七、sim 模式：不走 DDS，走 MuJoCo

sim 模式和 real 模式走的是同一段插值循环，出口不同：

```
sim:
  moveP(xyz) → IK → q_sol → movej lerp → self._viz.set_arm_q(q)
                                            ↑
                                    MuJoCo mj_forward
                                    刷新运动学姿态到窗口

real:
  moveP(xyz) → IK → q_sol → movej lerp → self._real.set_target(q, tau)
                                            ↑
                                    250Hz DDS 发布
                                    → 工控机 → CAN → 电机
```

sim 的 MuJoCo 窗口只跑 `mj_forward`（正运动学），不跑 `mj_step`（动力学）。它等于你手动用 FK 算出手的位置然后画出来——和 RViz 看 `/joint_states` 完全一样。

**sim 能验证的：** IK 算得对不对、插值轨迹合不合理、视觉上有没有穿模或奇异姿态。

**sim 不能验证的：** DDS 通不通、电机跟不跟得上、真机的机械偏差。

但 sim 已经把"算错了"的可能排除了。如果真机行为不对，问题一定在通信层或模型偏差，不在运控逻辑。这就是 sim2real 的核心价值——出错时你能立刻知道排查哪个方向。

---

## 八、完整数据流总结

```
你的代码: arm.movep(right_xyz=[0.36, -0.15, 0.10])
    │
    ▼
┌──────────────────────────────────────┐
│ IK 求解 (G1ArmIK.solve)              │
│   xyz → 4×4 → Ipopt 优化             │
│   代价 = 50×位置 + 0.5×姿态 + ...     │
│   → q_sol (10DoF) + tau (重力补偿)   │
│   耗时: ~10ms（取决于迭代次数）         │
└──────────────────┬───────────────────┘
                   │
                   ▼
┌──────────────────────────────────────┐
│ moveJ 插值 (G1Arm.movej)             │
│   100 步 lerp(q_now, q_target, a)     │
│   每 20ms 一步（50Hz）               │
│   软限位 clip、硬限位 reject           │
└──────────────────┬───────────────────┘
                   │ 每一步
                   ▼
┌──────────────────────────────────────┐
│ DDS 发布 (_RealArmSdk)               │
│   10DoF → 35 电机数组                │
│   motor_cmd[15~26].q/dq/kp/kd/tau    │
│   motor_cmd[29]=1（使能位）           │
│   250Hz 发到 rt/arm_sdk              │
└──────────────────┬───────────────────┘
                   │ 网线
                   ▼
┌──────────────────────────────────────┐
│ 电机驱动器固件（宇树，不开源）           │
│                                     │
│   位置环（kHz）:                     │
│     error = q_target - 编码器读数     │
│     torque = kp×error - kd×dq + tau  │
│                                     │
│   电流环（几十 kHz）:                 │
│     current = torque / Kt            │
│     PWM 闭环 → 线圈通电              │
│                                     │
│   电机转子转                          │
└──────────────────────────────────────┘
```

---

## 九、关键常数速查

| 参数 | 值 | 含义 | 位置 |
|------|-----|------|------|
| 控制频率 | 250Hz | 每 4ms 发一帧 DDS 消息 | arm.py `_RealArmSdk` |
| 插值频率 | 50Hz | movej 每 20ms 更新一步目标 | arm.py `G1Arm.movej` |
| 腕部 kp | 40 | 更软，防止 Dex3 重量导致抖动 | arm.py line 345 |
| 肩/肘 kp | 80 | 适中刚度 | arm.py line 348 |
| 腿/腰 kp | 300 | 锁死 | arm.py line 351 |
| 全局 kd | 1.5~3.0 | 阻尼 | arm.py line 346-352 |
| IK 位置权重 | 50 | 比姿态重要 100 倍 | g1_ik.py line 171 |
| IK 姿态权重 | 0.5 | 够用就行 | g1_ik.py line 171 |
| IK 收敛判断 | pos_err < 2cm, rot_err < 0.25rad | g1_ik.py line 232-233 |
| Ipopt 最大迭代 | 50 | 超了就放弃 | g1_ik.py line 179 |
| 工作空间 x | [0, 0.70] | 前伸范围（米） | arm.py `workspace_box` |
