#!/usr/bin/env python3
"""在 RViz 中显示相机视野梯形视锥（camera_color_optical_frame，随 TF 显示在 base_Link）。"""

from __future__ import annotations

import rclpy
from geometry_msgs.msg import Point
from rclpy.node import Node
from sensor_msgs.msg import CameraInfo
from visualization_msgs.msg import Marker, MarkerArray


def _image_corners_at_depth(
    fx: float,
    fy: float,
    cx: float,
    cy: float,
    width: int,
    height: int,
    depth: float,
) -> list[tuple[float, float, float]]:
    """图像四角反投影到光学系（+Z 前，+X 右，+Y 下）。"""
    corners_uv = [(0.0, 0.0), (float(width), 0.0), (float(width), float(height)), (0.0, float(height))]
    pts: list[tuple[float, float, float]] = []
    for u, v in corners_uv:
        x = (u - cx) * depth / fx
        y = (v - cy) * depth / fy
        pts.append((x, y, depth))
    return pts


def _pt(x: float, y: float, z: float) -> Point:
    p = Point()
    p.x = float(x)
    p.y = float(y)
    p.z = float(z)
    return p


class CameraFovMarkerNode(Node):
    def __init__(self) -> None:
        super().__init__("eagle_camera_fov_marker_node")

        self.declare_parameter("camera_frame", "camera_color_optical_frame")
        self.declare_parameter("marker_topic", "/eagle/camera_fov_markers")
        self.declare_parameter("camera_info_topic", "/eagle/camera_info")
        self.declare_parameter("fallback_camera_info_topic", "/rgb/camera_info")
        self.declare_parameter("near_m", 0.35)
        self.declare_parameter("far_m", 2.0)
        self.declare_parameter("default_width", 1280)
        self.declare_parameter("default_height", 720)
        self.declare_parameter("default_fx", 922.0)
        self.declare_parameter("default_fy", 922.0)
        self.declare_parameter("default_cx", 640.0)
        self.declare_parameter("default_cy", 360.0)
        self.declare_parameter("line_width", 0.015)
        self.declare_parameter("line_color_r", 0.2)
        self.declare_parameter("line_color_g", 0.85)
        self.declare_parameter("line_color_b", 1.0)
        self.declare_parameter("line_color_a", 0.95)
        self.declare_parameter("face_color_a", 0.12)
        self.declare_parameter("show_faces", True)
        self.declare_parameter("publish_hz", 2.0)

        self._camera_frame = str(self.get_parameter("camera_frame").value)
        marker_topic = str(self.get_parameter("marker_topic").value)
        info_topic = str(self.get_parameter("camera_info_topic").value)
        fallback_topic = str(self.get_parameter("fallback_camera_info_topic").value)
        self._near = max(0.05, float(self.get_parameter("near_m").value))
        self._far = max(self._near + 0.05, float(self.get_parameter("far_m").value))
        self._line_width = float(self.get_parameter("line_width").value)
        self._line_r = float(self.get_parameter("line_color_r").value)
        self._line_g = float(self.get_parameter("line_color_g").value)
        self._line_b = float(self.get_parameter("line_color_b").value)
        self._line_a = float(self.get_parameter("line_color_a").value)
        self._face_a = float(self.get_parameter("face_color_a").value)
        self._show_faces = bool(self.get_parameter("show_faces").value)

        self._fx = float(self.get_parameter("default_fx").value)
        self._fy = float(self.get_parameter("default_fy").value)
        self._cx = float(self.get_parameter("default_cx").value)
        self._cy = float(self.get_parameter("default_cy").value)
        self._w = int(self.get_parameter("default_width").value)
        self._h = int(self.get_parameter("default_height").value)
        self._intrinsics_from_msg = False

        self._pub = self.create_publisher(MarkerArray, marker_topic, 10)
        if info_topic:
            self.create_subscription(CameraInfo, info_topic, self._on_camera_info, 10)
        if fallback_topic and fallback_topic != info_topic:
            self.create_subscription(CameraInfo, fallback_topic, self._on_camera_info, 10)

        hz = max(0.2, float(self.get_parameter("publish_hz").value))
        self.create_timer(1.0 / hz, self._publish)
        self.get_logger().info(
            f"相机视锥: frame={self._camera_frame} near={self._near:.2f}m far={self._far:.2f}m "
            f"→ {marker_topic}"
        )

    def _on_camera_info(self, msg: CameraInfo) -> None:
        if len(msg.k) < 9 or msg.width <= 0 or msg.height <= 0:
            return
        self._fx = float(msg.k[0])
        self._fy = float(msg.k[4])
        self._cx = float(msg.k[2])
        self._cy = float(msg.k[5])
        self._w = int(msg.width)
        self._h = int(msg.height)
        if not self._intrinsics_from_msg:
            self._intrinsics_from_msg = True
            self.get_logger().info(
                f"视锥内参来自 CameraInfo: {self._w}x{self._h} "
                f"fx={self._fx:.1f} fy={self._fy:.1f}"
            )

    def _build_frustum_markers(self) -> MarkerArray:
        now = self.get_clock().now().to_msg()
        near_pts = _image_corners_at_depth(
            self._fx, self._fy, self._cx, self._cy, self._w, self._h, self._near
        )
        far_pts = _image_corners_at_depth(
            self._fx, self._fy, self._cx, self._cy, self._w, self._h, self._far
        )

        arr = MarkerArray()

        wire = Marker()
        wire.header.frame_id = self._camera_frame
        wire.header.stamp = now
        wire.ns = "camera_fov"
        wire.id = 0
        wire.type = Marker.LINE_LIST
        wire.action = Marker.ADD
        wire.scale.x = self._line_width
        wire.color.r = self._line_r
        wire.color.g = self._line_g
        wire.color.b = self._line_b
        wire.color.a = self._line_a
        wire.pose.orientation.w = 1.0
        wire.lifetime.sec = 0

        lines: list[Point] = []

        def add_edge(a, b):
            lines.append(_pt(*a))
            lines.append(_pt(*b))

        for i in range(4):
            j = (i + 1) % 4
            add_edge(near_pts[i], near_pts[j])
            add_edge(far_pts[i], far_pts[j])
            add_edge(near_pts[i], far_pts[i])

        wire.points = lines
        arr.markers.append(wire)

        if self._show_faces:
            faces = Marker()
            faces.header.frame_id = self._camera_frame
            faces.header.stamp = now
            faces.ns = "camera_fov"
            faces.id = 1
            faces.type = Marker.TRIANGLE_LIST
            faces.action = Marker.ADD
            faces.pose.orientation.w = 1.0
            faces.color.r = self._line_r
            faces.color.g = self._line_g
            faces.color.b = self._line_b
            faces.color.a = self._face_a
            faces.lifetime.sec = 0

            tris: list[Point] = []

            def add_quad(p0, p1, p2, p3):
                tris.extend([_pt(*p0), _pt(*p1), _pt(*p2), _pt(*p0), _pt(*p2), _pt(*p3)])

            for i in range(4):
                j = (i + 1) % 4
                add_quad(near_pts[i], near_pts[j], far_pts[j], far_pts[i])

            add_quad(near_pts[0], near_pts[1], near_pts[2], near_pts[3])
            add_quad(far_pts[0], far_pts[2], far_pts[1], far_pts[3])

            faces.points = tris
            arr.markers.append(faces)

        apex = Marker()
        apex.header.frame_id = self._camera_frame
        apex.header.stamp = now
        apex.ns = "camera_fov"
        apex.id = 2
        apex.type = Marker.SPHERE
        apex.action = Marker.ADD
        apex.pose.position.x = 0.0
        apex.pose.position.y = 0.0
        apex.pose.position.z = 0.0
        apex.pose.orientation.w = 1.0
        apex.scale.x = apex.scale.y = apex.scale.z = self._line_width * 2.5
        apex.color.r = 1.0
        apex.color.g = 0.9
        apex.color.b = 0.2
        apex.color.a = 0.9
        apex.lifetime.sec = 0
        arr.markers.append(apex)

        return arr

    def _publish(self) -> None:
        self._pub.publish(self._build_frustum_markers())


def main(args=None) -> None:
    rclpy.init(args=args)
    node = CameraFovMarkerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
