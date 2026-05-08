#!/usr/bin/env python3

import json
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32MultiArray
from rmf_fleet_msgs.msg import Location, PathRequest


class PathRequestNode(Node):
    def __init__(self):
        super().__init__("waypoints_to_path")

        # 🚀 Create subscriber for waypoints
        self.subscription = self.create_subscription(
            Float32MultiArray,
            "/waypoints",
            self.waypoints_callback,
            10
        )

        # 🚀 Create publisher for path requests
        self.path_publisher = self.create_publisher(PathRequest, "robot_path_requests", 10)

        # 🚀 Robot info (Modify as needed)
        self.fleet_name = "fleet1"
        self.robot_name = "TinyRobot1"
        self.task_id = "5"
        self.level_name = "B1"  # Modify if needed

        self.get_logger().info("✅ Path request node started, waiting for waypoints...")

    def waypoints_callback(self, msg):
        """Receives waypoints and creates a path request."""
        self.get_logger().info("📡 Received waypoints, generating path request...")

        waypoints = [(msg.data[i], msg.data[i+1]) for i in range(0, len(msg.data), 2)]
        
        # Convert to RMF path format
        path = []
        for x, y in waypoints:
            new_wp = Location()
            new_wp.x = float(x)
            new_wp.y = float(y)
            new_wp.yaw = 0.0  # Modify if needed
            new_wp.level_name = self.level_name
            path.append(new_wp)

        # Create PathRequest message
        path_request_msg = PathRequest()
        path_request_msg.fleet_name = self.fleet_name
        path_request_msg.robot_name = self.robot_name
        path_request_msg.task_id = self.task_id
        path_request_msg.path = path

        # ✅ Publish path request
        self.path_publisher.publish(path_request_msg)
        self.get_logger().info(f"🚀 Path request published with {len(path)} waypoints!")


def main():
    rclpy.init()
    node = PathRequestNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()

