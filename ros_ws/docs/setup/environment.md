# 环境配置

> 日期：2026-07-13
> 状态：已实现

---

## 一、Shell 初始化流程

每终端使用 Eagle ROS 前执行：

```bash
source ~/eagle/ros_ws/setup_eagle_ros.sh
```

### 脚本详解

| 步骤 | 操作 | 原因 |
|------|------|------|
| 1 | `unset ROS_DISTRO ROS_VERSION ROS_PYTHON_VERSION AMENT_PREFIX_PATH COLCON_PREFIX_PATH` | 清除旧 ROS 残留 |
| 2 | 从 `CMAKE_PREFIX_PATH` 剔除 noetic 路径 | Ubuntu 20→22 升级后常见残留 |
| 3 | `source /opt/ros/humble/setup.bash` | ROS2 Humble 基础环境 |
| 4 | `source ros_ws/install/setup.bash` | Eagle 自定义包路径 |
| 5 | `export ROS_DOMAIN_ID=0` | 默认 DDS 域 |

### 环境变量

| 变量 | 默认值 | 可覆写 | 说明 |
|------|--------|--------|------|
| `EAGLE_ROS_WS` | `$HOME/eagle/ros_ws` | `export EAGLE_ROS_WS=/custom/path` | 工作空间路径 |
| `ROS_DOMAIN_ID` | `0` | `export ROS_DOMAIN_ID=42` | DDS 域隔离 |

---

## 二、conda 环境集成

感知节点（`run/detect_kinect_live_3d.py --ros`）在 conda `locateanything` 环境下运行。

### 交互使用

```bash
conda activate locateanything
source ~/eagle/ros_ws/setup_eagle_ros.sh
cd ~/eagle/Embodied
python run/detect_kinect_live_yolo_3d.py --ros
```

### 验证 conda + ROS 集成

```bash
conda run -n locateanything bash -c "
  source /opt/ros/humble/setup.bash
  source ~/eagle/ros_ws/install/setup.bash
  python3 -c 'from eagle_interfaces.msg import ObjectPoseArray; print(\"OK\")'
"
```

如果报 import 错误，检查：
1. `ros_ws` 是否已编译（`colcon build --symlink-install`）
2. `setup_eagle_ros.sh` 是否成功 source（无报错）
3. conda 环境的 Python 是否可访问 `install/` 下的消息模块

### pip 依赖（conda 环境内）

手眼标定在 conda 环境下需要额外的 pip 包：

```bash
conda activate locateanything
pip install transforms3d websocket-client
```

---

## 三、ROS1 残留问题

如果系统从 Ubuntu 20.04 升级到 22.04，可能残留 `/opt/ros/noetic` 目录和 `~/.bashrc` 中的 `source /opt/ros/noetic/setup.bash`。

### 检测

```bash
echo $ROS_DISTRO          # 应为 humble，若为 noetic 则冲突
echo $CMAKE_PREFIX_PATH   # 不应包含 noetic
```

### 修复

1. 从 `~/.bashrc` 中注释/删除 `source /opt/ros/noetic/setup.bash`
2. 重启终端 或 `source ~/eagle/ros_ws/setup_eagle_ros.sh`（自动清理）

---

## 四、DDS 配置

默认使用 ROS2 Humble 自带的 Cyclone DDS（通过 `ROS_DOMAIN_ID`）。

### 多用户隔离

如果多人共用一台机器，设置不同的 `ROS_DOMAIN_ID`：

```bash
export ROS_DOMAIN_ID=42
source ~/eagle/ros_ws/setup_eagle_ros.sh
```

---

## 五、IDE / 开发配置

### PyCharm / VSCode Python 解释器

如需 IDE 的 Python 识别 ROS 包，将以下路径加入 `PYTHONPATH`：

```bash
/opt/ros/humble/lib/python3.10/site-packages
~/eagle/ros_ws/install/eagle_interfaces/lib/python3.10/site-packages
~/eagle/ros_ws/install/tron_interfaces/lib/python3.10/site-packages
```

或直接在 IDE 中使用 `setup_eagle_ros.sh` 环境启动。

### colcon 编译选项

```bash
# 只编译指定包
colcon build --symlink-install --packages-select eagle_viz_pkg

# 跳过未更改的包
colcon build --symlink-install --packages-skip-build-finished
```
