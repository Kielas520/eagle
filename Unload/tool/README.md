# Unload/tool — 工具与参数

| 文件 / 命令 | 干什么 | 动真机？ |
|-------------|--------|----------|
| `teach_passive.sh` / `teach_passive.py` | **臂被动示教**：持续 `kp=kd=0`，可手拖定位（腿锁定） | 发 lowcmd 被动，**可拖动** |
| `read_joints.sh` / `read_joints.py` | **只读**臂+Dex3 关节；`--teach` / `--save` 写入原子动作 JSON | **否** |
| `unload_poses.json` | 示教点库（home / via / pick / place / open / grasp…） | — |
| `poses_home.json` | smoke 用的简易 home（可逐步迁到 unload_poses） | — |
| `setup_sdk.sh` | 安装 CycloneDDS、挂 SDK、`pip -r requirements.txt` | 否 |
| `verify_sdk.sh` | 检查 import | 否 |
| `check_g1_connection.sh [网卡]` | 只读 `rt/lowstate` 心跳 | 否 |
| `env.sh`（上级） | 每个新终端 `source` | 否 |
| `cyclonedds.xml` | DDS 网卡模板 | — |

---

## 示教原子动作（对齐 TRON2 `read_joints`）

**重要：** G1D 语音「调试模式」只表示可发 `rt/lowcmd`，**不会**自动变成 TRON2 那种可拖动。默认手臂发沉、松手会垂回自然下垂。要手掰定位须先跑被动脚本。

1. 确认调试模式、无其它进程占 `rt/lowcmd`；急停在旁。  
2. **终端 1** — 持续被动（臂可拖，腿锁定）：

```bash
bash tool/teach_passive.sh --iface enxXXXX --yes
```

3. 双手托住小臂拖到目标位（注意重力）。  
4. **终端 2** — 读关节并保存：

```bash
bash tool/read_joints.sh --iface enxXXXX --save home
bash tool/read_joints.sh --iface enxXXXX --teach
```

5. 终端 1 按 `Ctrl+C` 结束被动。结果写入 `tool/unload_poses.json`。

| 参数 | 干什么 |
|------|--------|
| `--iface` | DDS 网卡 |
| `--once` | 读一次（默认行为） |
| `--loop 0.5` | 连续刷新 |
| `--save NAME` | 读一次并写入 `poses[NAME]` |
| `--teach` | 交互命名保存 |
| `--no-hand` | 只要臂 |
| `--json` | 一行 JSON 输出 |
| `--poses PATH` | 自定义 JSON 路径 |

完整指令说明见仓库根 [README.md](../README.md)。
