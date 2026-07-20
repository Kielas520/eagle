# 手眼标定

标定程序已独立为 `handeye_calib/`，零 ROS 依赖。

```bash
conda activate locateanything
cd ~/eagle/handeye_calib
python -m src.main --marker-size 0.064 --arm right
```

## 流程

```
[Enter] 采样 — 同时捕获 TCP 位姿 + ArUco 标记位姿
[d] 撤销上一组
[q] 求解 (Tsai-Lenz) + 保存 JSON
```

## 结果

标定结果保存至 `Embodied/calib_data/handeye/<日期>/`，抓取程序自动读取最新文件。

## 旧 ROS 标定

已删除。原 `ros_ws/` + `tron_handeye_pkg` 由 `handeye_calib/` + `src/ros2_bridge/` 替代。
