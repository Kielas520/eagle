"""手眼标定 — 独立 Python 程序（零 ROS 依赖）。

三层架构：
    config/defaults.yaml  →  全局默认配置（环境变量可覆盖）
    hardware/             →  硬件抽象（CameraProtocol / RobotProtocol）
    task/                 →  采集 + 求解

运行：
    python -m src.main
    python -m src.main --config my_config.yaml
    python -m src.main --marker-size 0.10 --arm left
"""
from __future__ import annotations

import argparse
import logging
import sys
from pathlib import Path

from .config.loader import load_config
from .hardware.camera import KinectArucoCamera
from .hardware.robot import Tron2Robot
from .task.collector import Collector
from .task.solver import save, solve

logger = logging.getLogger("handeye_calib")


def setup_logging(verbose: bool = False) -> None:
    logging.basicConfig(
        level=logging.DEBUG if verbose else logging.INFO,
        format="[%(asctime)s] [%(levelname)s] %(message)s",
        datefmt="%H:%M:%S",
    )


def main() -> int:
    parser = argparse.ArgumentParser(description="TRON2 手眼标定（独立 Python，无 ROS）")
    parser.add_argument("--config", "-c", default="", help="配置 YAML 路径（默认用内置 defaults.yaml）")
    # 以下参数覆盖 defaults.yaml 中对应字段
    parser.add_argument("--serial", default=None, help="Kinect 序列号")
    parser.add_argument("--ip", default=None, help="TRON2 IP")
    parser.add_argument("--arm", default=None, choices=("left", "right"))
    parser.add_argument("--marker-id", type=int, default=None)
    parser.add_argument("--marker-size", type=float, default=None, help="ArUco 边长（米）")
    parser.add_argument("--dictionary", default=None)
    parser.add_argument("--output", default=None, help="标定结果保存目录")
    parser.add_argument("--min-samples", type=int, default=None)
    parser.add_argument("--verbose", "-v", action="store_true")
    args = parser.parse_args()

    setup_logging(args.verbose)

    # ── 加载配置 ──
    if args.config:
        config = load_config(args.config)
    else:
        config = load_config()

    # CLI 参数覆盖
    if args.serial:
        config["camera"]["serial"] = args.serial
    if args.ip:
        config["robot"]["ip"] = args.ip
    if args.arm:
        config["robot"]["arm"] = args.arm
    if args.marker_id is not None:
        config["camera"]["marker_id"] = args.marker_id
    if args.marker_size is not None:
        config["camera"]["marker_size"] = args.marker_size
    if args.dictionary:
        config["camera"]["dictionary"] = args.dictionary
    if args.output:
        config["calibration"]["output_dir"] = args.output
    if args.min_samples is not None:
        config["calibration"]["min_samples"] = args.min_samples

    # ── 创建硬件 ──
    cam_cfg = config["camera"]
    rob_cfg = config["robot"]

    camera = KinectArucoCamera(
        serial=cam_cfg["serial"],
        marker_id=cam_cfg["marker_id"],
        marker_size=cam_cfg["marker_size"],
        dictionary=cam_cfg["dictionary"],
    )
    robot = Tron2Robot(
        ip=rob_cfg["ip"],
        port=rob_cfg["port"],
        accid=rob_cfg["accid"],
        arm=rob_cfg["arm"],
    )

    # ── 连接硬件 ──
    logger.info("连接相机 ...")
    try:
        camera.connect()
        camera.enable_window("ArUco Calibration")
        # 打印内参以便与 tron2 跨端对比
        K = camera._intrinsics
        logger.info(
            f"相机已连接 | fx={K.fx:.2f} fy={K.fy:.2f} cx={K.cx:.2f} cy={K.cy:.2f} "
            f"D=[{K.D[0]:.6f}, {K.D[1]:.6f}, {K.D[2]:.6f}, {K.D[3]:.6f}, "
            f"{K.D[4]:.6f}, {K.D[5]:.6f}, {K.D[6]:.6f}, {K.D[7]:.6f}]"
        )
    except Exception as e:
        logger.error(f"相机连接失败: {e}")
        return 1

    logger.info("验证机器人连接 ...")
    try:
        robot.connect()
        logger.info("机器人已连接")
    except Exception as e:
        logger.error(f"机器人连接失败: {e}")
        return 1

    # ── 采集 ──
    collector = Collector(camera, robot, config)
    samples = collector.run()
    collector.stop()

    if not samples:
        logger.info("取消（无采样数据）")
        camera.disconnect()
        camera.close_window()
        return 0

    # ── 求解 ──
    if not collector.state.solved:
        logger.info("取消（未求解）")
        camera.disconnect()
        camera.close_window()
        return 0

    logger.info(f"求解中 ({len(samples)} 组采样) ...")
    robot_poses = [s.T_base_tcp for s in samples]
    marker_poses = [s.T_cam_marker for s in samples]

    try:
        result = solve(robot_poses, marker_poses)
    except Exception as e:
        logger.error(f"求解失败: {e}")
        camera.disconnect()
        camera.close_window()
        return 1

    # ── 输出 ──
    print(f"\n重投影误差: {result.reproj_error:.6f} m")
    print(f"position:    {result.position}")
    print(f"orientation: {result.orientation}")

    # 保存路径
    output_dir = Path(config["calibration"]["output_dir"])
    if not output_dir.is_absolute():
        output_dir = Path(__file__).resolve().parents[2] / output_dir

    try:
        path = save(result, output_dir)
        print(f"\n标定完成！保存至: {path}")
    except Exception as e:
        logger.error(f"保存失败: {e}")
        return 1

    camera.disconnect()
    camera.close_window()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
