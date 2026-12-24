"""Standalone ROS 2 tf2 transform broadcaster for Bones (world -> odom -> base_link -> sensors).

Zero coupling to flight_controller or physics plugins: subscribes to /bones/odometry
and broadcasts standard static & dynamic transforms for RViz2, Foxglove Studio, and Nav2 tools.
"""

from __future__ import annotations

import rclpy
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster


def _make_static(parent: str, child: str, x: float, y: float, z: float, stamp) -> TransformStamped:
    t = TransformStamped()
    t.header.stamp = stamp
    t.header.frame_id = parent
    t.child_frame_id = child
    t.transform.translation.x = float(x)
    t.transform.translation.y = float(y)
    t.transform.translation.z = float(z)
    t.transform.rotation.w = 1.0
    return t


class BonesTfBroadcaster(Node):
    def __init__(self) -> None:
        super().__init__("bones_tf_broadcaster")
        self._dyn_br = TransformBroadcaster(self)
        self._static_br = StaticTransformBroadcaster(self)

        now = self.get_clock().now().to_msg()
        self._static_br.sendTransform([
            _make_static("world", "odom", 0.0, 0.0, 0.0, now),
            _make_static("base_link", "lidar_link", 0.0, 0.0, 0.24, now),
            _make_static("base_link", "front_camera_link", 0.42, 0.0, 0.02, now),
            _make_static("base_link", "gimbal_link", 0.12, 0.0, -0.14, now),
        ])
        self.create_subscription(Odometry, "/bones/odometry", self._on_odom, 20)

    def _on_odom(self, msg: Odometry) -> None:
        t = TransformStamped()
        t.header.stamp = self.get_clock().now().to_msg()
        t.header.frame_id = "odom"
        t.child_frame_id = "base_link"
        t.transform.translation.x = msg.pose.pose.position.x
        t.transform.translation.y = msg.pose.pose.position.y
        t.transform.translation.z = msg.pose.pose.position.z
        t.transform.rotation = msg.pose.pose.orientation
        self._dyn_br.sendTransform(t)


def main() -> None:
    rclpy.init()
    node = BonesTfBroadcaster()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
