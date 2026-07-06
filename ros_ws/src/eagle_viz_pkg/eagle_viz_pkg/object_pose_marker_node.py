#!/usr/bin/env python3
"""物体 3D 位姿 RViz Marker 可视化节点（参考 Magpie object_pose_marker_node）。"""

import rclpy
from rclpy.node import Node
from visualization_msgs.msg import Marker, MarkerArray
from eagle_interfaces.msg import ObjectPoseArray


class ObjectPoseMarkerNode(Node):

    def __init__(self):
        super().__init__("eagle_object_pose_marker_node")

        self.declare_parameter("topic", "/eagle/object_pose")
        self.declare_parameter("marker_topic", "/eagle/object_pose_markers")
        self.declare_parameter("marker_scale", 0.04)
        self.declare_parameter("marker_lifetime_sec", 0.5)

        topic = self.get_parameter("topic").value
        marker_topic = self.get_parameter("marker_topic").value
        self._scale = self.get_parameter("marker_scale").value
        self._lifetime = self.get_parameter("marker_lifetime_sec").value

        self._pub = self.create_publisher(MarkerArray, marker_topic, 10)
        self.create_subscription(ObjectPoseArray, topic, self._cb, 10)
        self.get_logger().info(f"订阅 {topic}，发布 Marker 到 {marker_topic}")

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
        markers = MarkerArray()
        n = len(msg.objects)
        if n == 0:
            return

        for i, obj in enumerate(msg.objects):
            frame = obj.header.frame_id or msg.header.frame_id or "camera_color_optical_frame"

            sphere = Marker()
            sphere.header.frame_id = frame
            sphere.header.stamp = now
            sphere.ns = "eagle_objects"
            sphere.id = i
            sphere.type = Marker.SPHERE
            sphere.action = Marker.ADD
            sphere.scale.x = self._scale * 2
            sphere.scale.y = self._scale * 2
            sphere.scale.z = self._scale * 2
            sphere.color.r, sphere.color.g, sphere.color.b = self._color_for_name(obj.item)
            sphere.color.a = 0.85
            sphere.lifetime.sec = int(self._lifetime)
            sphere.lifetime.nanosec = int((self._lifetime % 1) * 1e9)
            sphere.pose.position.x = float(obj.pose.position.x)
            sphere.pose.position.y = float(obj.pose.position.y)
            sphere.pose.position.z = float(obj.pose.position.z)
            sphere.pose.orientation.w = 1.0
            markers.markers.append(sphere)

            label = Marker()
            label.header.frame_id = frame
            label.header.stamp = now
            label.ns = "eagle_labels"
            label.id = i + n
            label.type = Marker.TEXT_VIEW_FACING
            label.action = Marker.ADD
            label.scale.z = self._scale * 2.5
            label.color.r = label.color.g = label.color.b = 1.0
            label.color.a = 1.0
            label.lifetime.sec = int(self._lifetime)
            label.lifetime.nanosec = int((self._lifetime % 1) * 1e9)
            label.text = f"{obj.item}\n({obj.pose.position.x:.2f},{obj.pose.position.y:.2f},{obj.pose.position.z:.2f})"
            label.pose.position.x = float(obj.pose.position.x)
            label.pose.position.y = float(obj.pose.position.y)
            label.pose.position.z = float(obj.pose.position.z) + self._scale * 2.5
            label.pose.orientation.w = 1.0
            markers.markers.append(label)

        self._pub.publish(markers)
        names = [o.item for o in msg.objects]
        self.get_logger().info(f"显示 {n} 个物体: {names}", throttle_duration_sec=1.0)


def main(args=None):
    rclpy.init(args=args)
    node = ObjectPoseMarkerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
