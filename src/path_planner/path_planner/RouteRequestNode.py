#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
import json
import subprocess
from std_msgs.msg import String


class RouteRequestNode(Node):

    def __init__(self):
        super().__init__('route_request_node')

        # Subscribe to route request topic
        self.subscription = self.create_subscription(
            String,
            '/route_request',
            self.route_callback,
            10
        )

        self.get_logger().info("Route Request Node Started")

    def route_callback(self, msg):
        data = json.loads(msg.data)
        robot_name = data["robot_name"]
        
        start_x = int(data["start_x"])
        start_y = int(data["start_y"])
        goal_x = int(data["goal_x"])
        goal_y = int(data["goal_y"])

 
        self.get_logger().info(
            f"Received Route Request: "
            f"Start({start_x}, {start_y}) "
            f"Goal({goal_x}, {goal_y})"
            
        )

        self.run_planner(start_x, start_y, goal_x, goal_y)

    def run_planner(self, start_x, start_y, goal_x, goal_y):

        cmd = [
            "ros2", "run", "path_planner", "AStarPlanner",
            "--ros-args",
            "-p", f"start_x:={start_x}",
            "-p", f"start_y:={start_y}",
            "-p", f"goal_x:={goal_x}",
            "-p", f"goal_y:={goal_y}"
        ]

        self.get_logger().info("Launching planner...")

        subprocess.Popen(cmd)


def main(args=None):
    rclpy.init(args=args)

    node = RouteRequestNode()

    rclpy.spin(node)

    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
