"""Publish the Gazebo odometry pose as the odom-to-base TF transform."""
from __future__ import annotations
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from geometry_msgs.msg import TransformStamped
from tf2_ros import TransformBroadcaster
from .tf_bridge_core import normalize_transform


class OdomTransformBroadcaster(Node):
    def __init__(self):
        super().__init__("autofleet_odom_tf_broadcaster")
        self.declare_parameter("odom_topic", "/model/vehicle_blue/odometry")
        topic = self.get_parameter("odom_topic").get_parameter_value().string_value
        self._broadcaster = TransformBroadcaster(self)
        self._subscription = self.create_subscription(Odometry, topic, self._on_odometry, 20)
        self.get_logger().info(f"Publishing TF from validated odometry on {topic}")

    def _on_odometry(self, message: Odometry):
        try:
            data = normalize_transform(
                message.header.frame_id,
                message.child_frame_id,
                {"x": message.pose.pose.position.x, "y": message.pose.pose.position.y, "z": message.pose.pose.position.z},
                {"x": message.pose.pose.orientation.x, "y": message.pose.pose.orientation.y,
                 "z": message.pose.pose.orientation.z, "w": message.pose.pose.orientation.w},
            )
        except ValueError as exc:
            self.get_logger().warning(f"Skipping invalid odometry TF sample: {exc}")
            return
        transform = TransformStamped()
        transform.header.stamp = message.header.stamp
        transform.header.frame_id = data["parent_frame"]
        transform.child_frame_id = data["child_frame"]
        transform.transform.translation.x = data["translation"]["x"]
        transform.transform.translation.y = data["translation"]["y"]
        transform.transform.translation.z = data["translation"]["z"]
        transform.transform.rotation.x = data["rotation"]["x"]
        transform.transform.rotation.y = data["rotation"]["y"]
        transform.transform.rotation.z = data["rotation"]["z"]
        transform.transform.rotation.w = data["rotation"]["w"]
        self._broadcaster.sendTransform(transform)


def main(args=None):
    rclpy.init(args=args)
    node = OdomTransformBroadcaster()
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
