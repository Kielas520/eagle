"""读取手眼标定 JSON → 发布 base_Link → rgb_camera_link 静态 TF。

替代原 ros_ws/src/tron_handeye_pkg/handeye_static_tf_node.py。
"""
from __future__ import annotations

import json
from pathlib import Path

try:
    import rclpy
    from geometry_msgs.msg import TransformStamped
    from rclpy.node import Node
    from tf2_ros import StaticTransformBroadcaster
    ROS_AVAILABLE = True
except ImportError:
    ROS_AVAILABLE = False


def _find_latest_calib(data_dir: str | Path) -> Path | None:
    """自动找最新的 calibration.json。"""
    data_dir = Path(data_dir)
    if not data_dir.is_dir():
        return None
    jsons = sorted(data_dir.rglob("*_calibration.json"))
    return jsons[-1] if jsons else None


def publish_handeye_tf(
    node: Node,
    calib_json: str = "",
    parent_frame: str = "base_Link",
    camera_frame: str = "rgb_camera_link",
) -> bool:
    """读取标定 JSON，发布 static TF。"""
    if not ROS_AVAILABLE:
        print("ROS2 not available")
        return False

    # 找 JSON
    if calib_json and Path(calib_json).is_file():
        path = Path(calib_json)
    else:
        path = _find_latest_calib(Path(__file__).resolve().parents[3] / "calib_data" / "handeye")
    if path is None:
        print("[static_tf] 未找到标定 JSON")
        return False

    data = json.loads(path.read_text(encoding="utf-8"))
    pos = data["position"]
    ori = data["orientation"]  # [x, y, z, w]

    t = TransformStamped()
    t.header.stamp = node.get_clock().now().to_msg()
    t.header.frame_id = parent_frame
    t.child_frame_id = camera_frame
    t.transform.translation.x, t.transform.translation.y, t.transform.translation.z = pos
    t.transform.rotation.x, t.transform.rotation.y, t.transform.rotation.z, t.transform.rotation.w = ori

    broadcaster = StaticTransformBroadcaster(node)
    broadcaster.sendTransform(t)
    print(f"[static_tf] {parent_frame} → {camera_frame} (from {path.name})")
    return True
