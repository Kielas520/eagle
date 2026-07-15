"""将相机系点变换到 base_Link（依赖手眼静态 TF）。

默认 TF（publish_eagle_bridge=false）：
  base_Link → rgb_camera_link
手眼 JSON 与深度反投影同为光学/pinhole 语义，故对光学系 XYZ 用
  lookup(base_Link ← rgb_camera_link) 即可。

若已开 eagle optical bridge，也可用 camera_color_optical_frame。
"""

from __future__ import annotations

from typing import Any

import numpy as np

try:
    import rclpy
    from rclpy.duration import Duration
    from rclpy.time import Time
    from tf2_ros import Buffer, TransformListener

    TF_AVAILABLE = True
except ImportError:
    TF_AVAILABLE = False


def _quat_apply(qx: float, qy: float, qz: float, qw: float, v: np.ndarray) -> np.ndarray:
    """Rotate vector by quaternion (x,y,z,w)."""
    qvec = np.array([qx, qy, qz], dtype=np.float64)
    uv = np.cross(qvec, v)
    uuv = np.cross(qvec, uv)
    return v + 2.0 * (qw * uv + uuv)


class CamToBaseTransformer:
    """挂在现有 ROS Node 上，监听 TF，把相机系 XYZ 转到 target_frame。"""

    def __init__(
        self,
        node: Any,
        *,
        target_frame: str = "base_Link",
        source_frames: tuple[str, ...] = ("rgb_camera_link", "camera_color_optical_frame"),
    ) -> None:
        if not TF_AVAILABLE:
            raise RuntimeError("tf2_ros 不可用，无法变换到 base_Link")
        self._node = node
        self._target = target_frame
        self._sources = source_frames
        self._buffer = Buffer(cache_time=Duration(seconds=30.0))
        self._listener = TransformListener(self._buffer, node)
        self._active_source: str | None = None
        self._warned = False

    @property
    def target_frame(self) -> str:
        return self._target

    @property
    def source_frame(self) -> str | None:
        return self._active_source

    def spin_once(self) -> None:
        rclpy.spin_once(self._node, timeout_sec=0)

    def _resolve_source(self) -> str | None:
        if self._active_source is not None:
            return self._active_source
        for src in self._sources:
            try:
                self._buffer.lookup_transform(self._target, src, Time())
                self._active_source = src
                self._node.get_logger().info(
                    f"XYZ→{self._target} 使用 TF: {self._target} ← {src}"
                )
                return src
            except Exception:
                continue
        return None

    def transform_xyz(
        self,
        xyz_list: list[tuple[float, float, float] | None],
    ) -> list[tuple[float, float, float] | None] | None:
        """失败返回 None（调用方应回退打印相机系）。"""
        self.spin_once()
        src = self._resolve_source()
        if src is None:
            if not self._warned:
                print(
                    f"[xyz] 等待 TF {self._target} ← "
                    + " / ".join(self._sources)
                    + "（请先启动 kinect_live_3d_viz 或 handeye static TF）",
                    flush=True,
                )
                self._warned = True
            return None

        try:
            tf = self._buffer.lookup_transform(self._target, src, Time())
        except Exception as exc:
            if not self._warned:
                print(f"[xyz] TF 查询失败: {exc}", flush=True)
                self._warned = True
            return None

        tr = tf.transform.translation
        rot = tf.transform.rotation
        t = np.array([tr.x, tr.y, tr.z], dtype=np.float64)
        out: list[tuple[float, float, float] | None] = []
        for xyz in xyz_list:
            if xyz is None:
                out.append(None)
                continue
            p = np.array(xyz, dtype=np.float64)
            pb = _quat_apply(rot.x, rot.y, rot.z, rot.w, p) + t
            out.append((float(pb[0]), float(pb[1]), float(pb[2])))
        self._warned = False
        return out
