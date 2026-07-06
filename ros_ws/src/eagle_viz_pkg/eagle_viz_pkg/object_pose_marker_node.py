#!/usr/bin/env python3
"""物体 3D 位姿 RViz Marker 可视化（world 坐标系，Z 向上，原点在地面）。"""

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Point
from visualization_msgs.msg import Marker, MarkerArray
from eagle_interfaces.msg import ObjectPoseArray


def optical_to_world(x: float, y: float, z: float, camera_height: float):
    """相机光学系 → world（Z 向上，原点在地面）。"""
    return x, y, camera_height - z


class ObjectPoseMarkerNode(Node):

    def __init__(self):
        super().__init__("eagle_object_pose_marker_node")

        self.declare_parameter("topic", "/eagle/object_pose")
        self.declare_parameter("marker_topic", "/eagle/object_pose_markers")
        self.declare_parameter("world_frame", "world")
        self.declare_parameter("camera_height_m", 1.525)
        self.declare_parameter("marker_scale", 0.03)
        self.declare_parameter("marker_lifetime_sec", 0.8)
        self.declare_parameter("show_camera", True)
        self.declare_parameter("show_ground", True)
        self.declare_parameter("show_ray", True)
        self.declare_parameter("show_conveyor", True)
        self.declare_parameter("conveyor_target", "mouse")
        self.declare_parameter("conveyor_length_m", 1.2)
        self.declare_parameter("conveyor_width_m", 0.8)
        self.declare_parameter("conveyor_thickness_m", 0.01)
        self.declare_parameter("conveyor_z_smooth_alpha", 0.35)

        topic = self.get_parameter("topic").value
        marker_topic = self.get_parameter("marker_topic").value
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

        self._pub = self.create_publisher(MarkerArray, marker_topic, 10)
        self.create_subscription(ObjectPoseArray, topic, self._cb, 10)
        self._pub_scene_once()
        self.get_logger().info(
            f"订阅 {topic}，Fixed Frame 请设为 {self._world}（地面 z=0，相机 z={self._height:.2f}m）"
        )

    def _marker_lifetime(self):
        sec = int(self._lifetime)
        nsec = int((self._lifetime % 1) * 1e9)
        return sec, nsec

    def _pub_scene_once(self):
        markers = MarkerArray()
        now = self.get_clock().now().to_msg()

        if self._show_ground:
            ground = Marker()
            ground.header.frame_id = self._world
            ground.header.stamp = now
            ground.ns = "scene"
            ground.id = 900
            ground.type = Marker.CUBE
            ground.action = Marker.ADD
            ground.pose.position.x = 0.0
            ground.pose.position.y = 0.0
            ground.pose.position.z = -0.005
            ground.pose.orientation.w = 1.0
            ground.scale.x = 1.2
            ground.scale.y = 1.2
            ground.scale.z = 0.01
            ground.color.r = 0.35
            ground.color.g = 0.35
            ground.color.b = 0.38
            ground.color.a = 0.45
            ground.lifetime.sec = 0
            markers.markers.append(ground)

        if self._show_camera:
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

            cam_label = Marker()
            cam_label.header.frame_id = self._world
            cam_label.header.stamp = now
            cam_label.ns = "scene"
            cam_label.id = 902
            cam_label.type = Marker.TEXT_VIEW_FACING
            cam_label.action = Marker.ADD
            cam_label.pose.position.x = 0.0
            cam_label.pose.position.y = 0.0
            cam_label.pose.position.z = float(self._height) + self._scale * 5
            cam_label.pose.orientation.w = 1.0
            cam_label.scale.z = 0.06
            cam_label.color.r = cam_label.color.g = cam_label.color.b = 1.0
            cam_label.color.a = 1.0
            cam_label.text = f"camera (z={self._height:.2f}m)"
            cam_label.lifetime.sec = 0
            markers.markers.append(cam_label)

        if markers.markers:
            self._pub.publish(markers)

    @staticmethod
    def _smooth(prev: float | None, value: float, alpha: float) -> float:
        if prev is None:
            return value
        return alpha * value + (1.0 - alpha) * prev

    def _find_conveyor_pose(self, msg: ObjectPoseArray):
        """取 conveyor_target 匹配物体的 world 坐标；无匹配时用第一个目标。"""
        target = self._conveyor_target.lower()
        candidates = []
        for obj in msg.objects:
            ox = float(obj.pose.position.x)
            oy = float(obj.pose.position.y)
            oz = float(obj.pose.position.z)
            wx, wy, wz = optical_to_world(ox, oy, oz, self._height)
            if target in obj.item.lower():
                return wx, wy, wz
            candidates.append((wx, wy, wz))
        if candidates:
            return candidates[0]
        return None

    def _append_conveyor_marker(self, markers: MarkerArray, now, sec: int, nsec: int):
        if not self._show_conveyor or self._conveyor_z is None:
            return

        half_t = self._conveyor_thickness * 0.5
        belt = Marker()
        belt.header.frame_id = self._world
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

        label = Marker()
        label.header.frame_id = self._world
        label.header.stamp = now
        label.ns = "conveyor"
        label.id = 1
        label.type = Marker.TEXT_VIEW_FACING
        label.action = Marker.ADD
        label.pose.position.x = float(self._conveyor_x)
        label.pose.position.y = float(self._conveyor_y) - self._conveyor_width * 0.45
        label.pose.position.z = float(self._conveyor_z) + 0.04
        label.pose.orientation.w = 1.0
        label.scale.z = 0.045
        label.color.r = 0.85
        label.color.g = 0.85
        label.color.b = 0.85
        label.color.a = 0.9
        label.text = f"conveyor z={self._conveyor_z:.3f}m"
        label.lifetime.sec = sec
        label.lifetime.nanosec = nsec
        markers.markers.append(label)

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

        pose = self._find_conveyor_pose(msg)
        if pose is not None:
            _wx, _wy, wz0 = pose
            self._conveyor_z = self._smooth(self._conveyor_z, wz0, self._conveyor_alpha)
            self._conveyor_x = 0.0
            self._conveyor_y = 0.0

        for i, obj in enumerate(msg.objects):
            ox = float(obj.pose.position.x)
            oy = float(obj.pose.position.y)
            oz = float(obj.pose.position.z)
            wx, wy, wz = optical_to_world(ox, oy, oz, self._height)

            if self._show_ray:
                ray = Marker()
                ray.header.frame_id = self._world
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
                p0 = Point(x=0.0, y=0.0, z=float(self._height))
                p1 = Point(x=wx, y=wy, z=wz)
                ray.points = [p0, p1]
                markers.markers.append(ray)

            sphere = Marker()
            sphere.header.frame_id = self._world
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
            sphere.pose.position.x = wx
            sphere.pose.position.y = wy
            sphere.pose.position.z = wz
            sphere.pose.orientation.w = 1.0
            markers.markers.append(sphere)

            label = Marker()
            label.header.frame_id = self._world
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
            label.text = (
                f"{obj.item}\n"
                f"world: ({wx:.2f}, {wy:.2f}, {wz:.2f})\n"
                f"cam: ({ox:.2f}, {oy:.2f}, {oz:.2f})"
            )
            label.pose.position.x = wx
            label.pose.position.y = wy
            label.pose.position.z = wz + self._scale * 4
            label.pose.orientation.w = 1.0
            markers.markers.append(label)

        self._append_conveyor_marker(markers, now, sec, nsec)
        self._pub.publish(markers)
        names = [o.item for o in msg.objects]
        self.get_logger().info(f"显示 {n} 个物体 (world): {names}", throttle_duration_sec=1.0)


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
