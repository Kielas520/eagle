#!/usr/bin/env python3
"""物体 3D 位姿 RViz Marker 可视化。

coordinate_mode:
  base_link — Marker 在 camera_color_optical_frame，RViz Fixed Frame=base_Link（依赖手眼 TF）
  world     — 旧版：假 world 地面 + camera_height_m（兼容 object_pose_marker.yaml）
"""

from __future__ import annotations

import rclpy
from geometry_msgs.msg import Point, PointStamped
from rclpy.duration import Duration
from rclpy.node import Node
from tf2_ros import Buffer, TransformListener
from visualization_msgs.msg import Marker, MarkerArray

from eagle_interfaces.msg import ObjectPoseArray


def optical_to_world(x: float, y: float, z: float, camera_height: float):
    return x, y, camera_height - z


class ObjectPoseMarkerNode(Node):

    def __init__(self):
        super().__init__("eagle_object_pose_marker_node")

        self.declare_parameter("topic", "/eagle/object_pose")
        self.declare_parameter("marker_topic", "/eagle/object_pose_markers")
        self.declare_parameter("coordinate_mode", "base_link")
        self.declare_parameter("fixed_frame", "base_Link")
        self.declare_parameter("camera_frame", "camera_color_optical_frame")
        self.declare_parameter("world_frame", "world")
        self.declare_parameter("camera_height_m", 1.525)
        self.declare_parameter("marker_scale", 0.03)
        self.declare_parameter("marker_lifetime_sec", 0.8)
        self.declare_parameter("show_camera", False)
        self.declare_parameter("show_ground", True)
        self.declare_parameter("show_ray", True)
        self.declare_parameter("show_conveyor", False)
        self.declare_parameter("conveyor_target", "mouse")
        self.declare_parameter("conveyor_length_m", 1.2)
        self.declare_parameter("conveyor_width_m", 0.8)
        self.declare_parameter("conveyor_thickness_m", 0.01)
        self.declare_parameter("conveyor_z_smooth_alpha", 0.35)

        self._topic = self.get_parameter("topic").value
        marker_topic = self.get_parameter("marker_topic").value
        self._mode = str(self.get_parameter("coordinate_mode").value).lower()
        self._fixed = self.get_parameter("fixed_frame").value
        self._camera = self.get_parameter("camera_frame").value
        self._world = self.get_parameter("world_frame").value
        self._height = self.get_parameter("camera_height_m").value
        self._scale = self.get_parameter("marker_scale").value
        self._lifetime = self.get_parameter("marker_lifetime_sec").value
        self._show_camera = self.get_parameter("show_camera").value
        self._show_ground = self.get_parameter("show_ground").value
        self._show_ray = self.get_parameter("show_ray").value
        self._show_conveyor = self.get_parameter("show_conveyor").value
        self._conveyor_target = self.get_parameter("conveyor_target").value
        self._conveyor_length = self.get_parameter("conveyor_length_m").value
        self._conveyor_width = self.get_parameter("conveyor_width_m").value
        self._conveyor_thickness = self.get_parameter("conveyor_thickness_m").value
        self._conveyor_alpha = self.get_parameter("conveyor_z_smooth_alpha").value
        self._conveyor_x = None
        self._conveyor_y = None
        self._conveyor_z = None

        self._display_frame = self._fixed if self._mode == "base_link" else self._world
        self._tf_buffer = Buffer()
        self._tf_listener = TransformListener(self._tf_buffer, self)

        self._pub = self.create_publisher(MarkerArray, marker_topic, 10)
        self.create_subscription(ObjectPoseArray, self._topic, self._cb, 10)
        self._pub_scene_once()
        if self._mode == "base_link":
            self.get_logger().info(
                f"订阅 {self._topic}，Fixed Frame={self._fixed}，"
                f"物体 Marker 在 {self._camera}（由手眼 TF 变换显示）"
            )
        else:
            self.get_logger().info(
                f"订阅 {self._topic}，Fixed Frame={self._world}（legacy world 模式）"
            )

    def _marker_lifetime(self):
        sec = int(self._lifetime)
        nsec = int((self._lifetime % 1) * 1e9)
        return sec, nsec

    def _transform_to_fixed(
        self, src_frame: str, x: float, y: float, z: float
    ) -> tuple[float, float, float] | None:
        pt = PointStamped()
        pt.header.frame_id = src_frame
        pt.header.stamp = self.get_clock().now().to_msg()
        pt.point.x = float(x)
        pt.point.y = float(y)
        pt.point.z = float(z)
        try:
            out = self._tf_buffer.transform(
                pt, self._fixed, timeout=Duration(seconds=0.3)
            )
            return float(out.point.x), float(out.point.y), float(out.point.z)
        except Exception:
            return None

    def _pub_scene_once(self):
        markers = MarkerArray()
        now = self.get_clock().now().to_msg()
        scene_frame = self._display_frame

        if self._show_ground:
            ground = Marker()
            ground.header.frame_id = scene_frame
            ground.header.stamp = now
            ground.ns = "scene"
            ground.id = 900
            ground.type = Marker.CUBE
            ground.action = Marker.ADD
            ground.pose.position.x = 0.0
            ground.pose.position.y = 0.0
            ground.pose.position.z = -0.005
            ground.pose.orientation.w = 1.0
            ground.scale.x = 2.0 if self._mode == "base_link" else 1.2
            ground.scale.y = 2.0 if self._mode == "base_link" else 1.2
            ground.scale.z = 0.01
            ground.color.r = 0.35
            ground.color.g = 0.35
            ground.color.b = 0.38
            ground.color.a = 0.45
            ground.lifetime.sec = 0
            markers.markers.append(ground)

        if self._show_camera and self._mode == "world":
            cam = Marker()
            cam.header.frame_id = self._world
            cam.header.stamp = now
            cam.ns = "scene"
            cam.id = 901
            cam.type = Marker.SPHERE
            cam.action = Marker.ADD
            cam.pose.position.x = 0.0
            cam.pose.position.y = 0.0
            cam.pose.position.z = float(self._height)
            cam.pose.orientation.w = 1.0
            cam.scale.x = self._scale * 3
            cam.scale.y = self._scale * 3
            cam.scale.z = self._scale * 3
            cam.color.r = 0.2
            cam.color.g = 0.6
            cam.color.b = 1.0
            cam.color.a = 0.9
            cam.lifetime.sec = 0
            markers.markers.append(cam)

        if markers.markers:
            self._pub.publish(markers)

    @staticmethod
    def _smooth(prev: float | None, value: float, alpha: float) -> float:
        if prev is None:
            return value
        return alpha * value + (1.0 - alpha) * prev

    def _object_coords(self, msg: ObjectPoseArray, obj):
        ox = float(obj.pose.position.x)
        oy = float(obj.pose.position.y)
        oz = float(obj.pose.position.z)
        src_frame = obj.header.frame_id or msg.header.frame_id or self._camera

        if self._mode == "base_link":
            base = self._transform_to_fixed(src_frame, ox, oy, oz)
            if base is not None:
                bx, by, bz = base
            else:
                bx = by = bz = float("nan")
            return src_frame, ox, oy, oz, bx, by, bz

        wx, wy, wz = optical_to_world(ox, oy, oz, self._height)
        return self._world, wx, wy, wz, ox, oy, oz

    def _find_conveyor_pose(self, msg: ObjectPoseArray):
        target = self._conveyor_target.lower()
        candidates = []
        for obj in msg.objects:
            _frame, sx, sy, sz, aux_x, aux_y, aux_z = self._object_coords(msg, obj)
            if self._mode == "base_link":
                dx, dy, dz = aux_x, aux_y, aux_z
            else:
                dx, dy, dz = sx, sy, sz
            if target in obj.item.lower():
                return dx, dy, dz
            candidates.append((dx, dy, dz))
        if candidates:
            return candidates[0]
        return None

    def _append_conveyor_marker(self, markers: MarkerArray, now, sec: int, nsec: int):
        if not self._show_conveyor or self._conveyor_z is None:
            return

        half_t = self._conveyor_thickness * 0.5
        belt = Marker()
        belt.header.frame_id = self._display_frame
        belt.header.stamp = now
        belt.ns = "conveyor"
        belt.id = 0
        belt.type = Marker.CUBE
        belt.action = Marker.ADD
        belt.pose.position.x = float(self._conveyor_x)
        belt.pose.position.y = float(self._conveyor_y)
        belt.pose.position.z = float(self._conveyor_z) - half_t
        belt.pose.orientation.w = 1.0
        belt.scale.x = float(self._conveyor_length)
        belt.scale.y = float(self._conveyor_width)
        belt.scale.z = float(self._conveyor_thickness)
        belt.color.r = 0.18
        belt.color.g = 0.18
        belt.color.b = 0.20
        belt.color.a = 0.72
        belt.lifetime.sec = sec
        belt.lifetime.nanosec = nsec
        markers.markers.append(belt)

    @staticmethod
    def _color_for_name(name: str):
        colors = [
            (1.0, 0.3, 0.3),
            (0.3, 1.0, 0.3),
            (0.3, 0.3, 1.0),
            (1.0, 1.0, 0.3),
            (1.0, 0.3, 1.0),
            (0.3, 1.0, 1.0),
            (1.0, 0.6, 0.2),
        ]
        return colors[abs(hash(name)) % len(colors)]

    def _cb(self, msg: ObjectPoseArray):
        now = self.get_clock().now().to_msg()
        sec, nsec = self._marker_lifetime()
        markers = MarkerArray()
        n = len(msg.objects)
        if n == 0:
            return

        if self._show_conveyor:
            pose = self._find_conveyor_pose(msg)
            if pose is not None:
                dx, dy, dz = pose
                self._conveyor_z = self._smooth(self._conveyor_z, dz, self._conveyor_alpha)
                self._conveyor_x = dx if self._mode == "world" else 0.0
                self._conveyor_y = dy if self._mode == "world" else 0.0

        for i, obj in enumerate(msg.objects):
            marker_frame, sx, sy, sz, aux_x, aux_y, aux_z = self._object_coords(msg, obj)
            if self._mode == "base_link":
                ox, oy, oz = sx, sy, sz
                bx, by, bz = aux_x, aux_y, aux_z
            else:
                ox, oy, oz = aux_x, aux_y, aux_z
                bx = by = bz = sx

            if self._show_ray:
                ray = Marker()
                ray.header.frame_id = (
                    self._camera if self._mode == "base_link" else self._world
                )
                ray.header.stamp = now
                ray.ns = "rays"
                ray.id = i
                ray.type = Marker.LINE_STRIP
                ray.action = Marker.ADD
                ray.scale.x = 0.004
                ray.color.r = 1.0
                ray.color.g = 0.8
                ray.color.b = 0.2
                ray.color.a = 0.7
                ray.lifetime.sec = sec
                ray.lifetime.nanosec = nsec
                if self._mode == "base_link":
                    p0 = Point(x=0.0, y=0.0, z=0.0)
                    p1 = Point(x=ox, y=oy, z=oz)
                else:
                    p0 = Point(x=0.0, y=0.0, z=float(self._height))
                    p1 = Point(x=sx, y=sy, z=sz)
                ray.points = [p0, p1]
                markers.markers.append(ray)

            sphere = Marker()
            sphere.header.frame_id = marker_frame
            sphere.header.stamp = now
            sphere.ns = "objects"
            sphere.id = i
            sphere.type = Marker.SPHERE
            sphere.action = Marker.ADD
            sphere.scale.x = self._scale * 2.5
            sphere.scale.y = self._scale * 2.5
            sphere.scale.z = self._scale * 2.5
            sphere.color.r, sphere.color.g, sphere.color.b = self._color_for_name(obj.item)
            sphere.color.a = 0.9
            sphere.lifetime.sec = sec
            sphere.lifetime.nanosec = nsec
            sphere.pose.position.x = sx
            sphere.pose.position.y = sy
            sphere.pose.position.z = sz
            sphere.pose.orientation.w = 1.0
            markers.markers.append(sphere)

            label = Marker()
            label.header.frame_id = marker_frame
            label.header.stamp = now
            label.ns = "labels"
            label.id = i + n
            label.type = Marker.TEXT_VIEW_FACING
            label.action = Marker.ADD
            label.scale.z = 0.05
            label.color.r = label.color.g = label.color.b = 1.0
            label.color.a = 1.0
            label.lifetime.sec = sec
            label.lifetime.nanosec = nsec
            if self._mode == "base_link":
                base_txt = (
                    f"({bx:.2f}, {by:.2f}, {bz:.2f})"
                    if bx == bx
                    else "TF pending"
                )
                label.text = (
                    f"{obj.item}\n"
                    f"base: {base_txt}\n"
                    f"cam: ({ox:.2f}, {oy:.2f}, {oz:.2f})"
                )
            else:
                label.text = (
                    f"{obj.item}\n"
                    f"world: ({sx:.2f}, {sy:.2f}, {sz:.2f})\n"
                    f"cam: ({ox:.2f}, {oy:.2f}, {oz:.2f})"
                )
            label.pose.position.x = sx
            label.pose.position.y = sy
            label.pose.position.z = sz + self._scale * 4
            label.pose.orientation.w = 1.0
            markers.markers.append(label)

        self._append_conveyor_marker(markers, now, sec, nsec)
        self._pub.publish(markers)
        names = [o.item for o in msg.objects]
        self.get_logger().info(
            f"显示 {n} 个物体 ({self._display_frame}): {names}",
            throttle_duration_sec=1.0,
        )


def safe_shutdown():
    if rclpy.ok():
        rclpy.shutdown()


def main(args=None):
    rclpy.init(args=args)
    node = ObjectPoseMarkerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        safe_shutdown()


if __name__ == "__main__":
    main()
