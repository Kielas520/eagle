# 标定 → 真机抓取（全流程）

> 环境装好后日常按此顺序即可。细节见 [TRON_HANDEYE_BRINGUP.md](TRON_HANDEYE_BRINGUP.md)、[BRINGUP.md](BRINGUP.md)。

**重要**：标定用 **Azure ROS 驱动**；抓取用 **pyk4a**。二者互斥——开抓取前必须关掉标定 bringup。

---

## 0. 一次性环境（新机）

```bash
bash ~/eagle/ros_ws/scripts/install_handeye_deps.sh
bash ~/eagle/ros_ws/scripts/install_kinect_ros_driver.sh
cd ~/handeye_calibration && colcon build --symlink-install
cd ~/eagle/ros_ws && colcon build --symlink-install \
  --packages-select tron_description tron_sim_pkg tron_handeye_pkg \
  --cmake-args -DPython3_EXECUTABLE=/usr/bin/python3
mkdir -p ~/eagle/Embodied/calibration/handeye
```

ArUco 黑色边长写入 `~/eagle/ros_ws/src/tron_handeye_pkg/config/tron_handeye.yaml` → `marker_size`（默认 `0.10`）。板贴**右臂 TCP**。

---

## 1. 手眼标定

**终端 A（常驻）**

```bash
cd ~/eagle/Embodied
SENSOR_SN=000030413612 bash tool/tron_handeye_bringup.sh
```

**终端 B（自检，可选）**

```bash
source ~/eagle/ros_ws/setup_eagle_ros.sh
ros2 topic hz /rgb/image_raw
ros2 topic echo /end_pose --once
ros2 topic echo /aruco_single/pose --once
```

**终端 B（采集）**

```bash
cd ~/eagle/Embodied
bash tool/tron_handeye_calibrate.sh
```

| 键 | 作用 |
|----|------|
| Enter | 采一组（手拖臂，脚本不动臂） |
| d | 撤销 |
| q | 求解保存（建议 ≥15 组） |

结果：`calibration/handeye/YYYY-MM-DD/*_calibration.json`

**验标（可选，bringup 仍开）**

```bash
JSON=~/eagle/Embodied/calibration/handeye/<你的文件>_calibration.json
source ~/handeye_calibration/install/setup.bash
ros2 run handeye_calibration verify_handeye_json "$JSON" --from-aruco
```

---

## 2. 切到抓取（停标定栈）

```bash
# 终端 A：Ctrl+C 停掉 tron_handeye_bringup
# 确认 Kinect 未被 ROS 占用后再开抓取
```

抓取脚本**自动读** `calibration/handeye/` 下最新 `*_calibration.json`（`grasp_params.json` 里 `handeye_json: null`）。指定某次：

```bash
--handeye-json calibration/handeye/.../xxx_calibration.json
```

---

## 3. 划定 ROI（建议，停 bringup 后）

只抓画面里划定矩形内的目标（框中心须落在 ROI 内）。写入 `grasp_params.json` → `vision.roi`。

```bash
cd ~/eagle/Embodied
bash tool/draw_grasp_roi.sh
```

| 键/操作 | 作用 |
|---------|------|
| 左键拖拽 | 划 ROI |
| r | 清空 |
| s / Enter | 保存并退出（`enabled=true`） |
| q | 不保存退出 |

关 ROI：把 `vision.roi.enabled` 改为 `false`。

---

## 4. 真机抓取启动

```bash
cd ~/eagle/Embodied
# 先 dry-run 看目标/路点（不加 --yes 不动臂）
bash tool/locate_grasp.sh --preview --text "objects on the table" --use-close-box-yaw

# 确认无误后再真机（text 用英文直引号 "..."，勿用弯引号）
bash tool/locate_grasp.sh --loop --text "objects on the table" --use-close-box-yaw --yes
```

日志应有：`[handeye] .../xxx_calibration.json` 与 `cam → base`。

| 项 | 说明 |
|----|------|
| 参数 | `tool/grasp_params.json` |
| 默认 | 无 `--yes` = dry-run |
| 停 | Ctrl+C；叠窗按 `q` |
| home/via/drop | `tool/locate_grasp_home.json` |

---

## 流程简图

```text
bringup(ROS+Kinect) → calibrate → 保存 JSON
        ↓ Ctrl+C 停 bringup
draw_grasp_roi（可选）→ 写入 vision.roi
        ↓
locate_grasp（pyk4a 读最新手眼 JSON）→ home → 抓 → via → drop → home
```
