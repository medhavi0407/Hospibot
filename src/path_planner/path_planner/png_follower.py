#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
import cv2
import numpy as np
from rmf_fleet_msgs.msg import Location, PathRequest

class PngFollower(Node):
    def __init__(self):
        super().__init__("png_follower")
        
        # 1. Setup Publisher
        self.path_publisher = self.create_publisher(PathRequest, "robot_path_requests", 10)
        
        # 2. Map Configuration
        self.image_path = "/home/anmol2710/Desktop/drawn_path.png"
        self.origin_x = -14.6
        self.origin_y = -37.1
        self.resolution = 0.05
        
        self.get_logger().info("📷 PNG Follower Node Initialized. Reading image...")
        self.extract_and_dispatch()

    def extract_and_dispatch(self):
        # 1. Load the image
        img = cv2.imread(self.image_path)
        if img is None:
            self.get_logger().error(f"❌ Could not load {self.image_path}. Check the file path!")
            return

        # 2. Find the RED pixels (BGR format: Blue=0, Green=0, Red=255)
        # We use a threshold to catch pure red lines
        lower_red = np.array([0, 0, 200])
        upper_red = np.array([50, 50, 255])
        mask = cv2.inRange(img, lower_red, upper_red)

        # Get all (y, x) pixel coordinates that are red
        pixels = np.column_stack(np.where(mask > 0))
        
        if len(pixels) == 0:
            self.get_logger().error("❌ No RED line found in the image. Draw a pure red line!")
            return
            
        self.get_logger().info(f"🔴 Found {len(pixels)} red pixels. Processing path...")

        # 3. Order the pixels (Nearest Neighbor sorting to create a continuous line)
        # We start at one end of the drawn line
        ordered_pixels = []
        current_pt = pixels[0] # Pick arbitrary starting pixel
        unvisited = pixels.tolist()
        
        while unvisited:
            # Find the closest next pixel
            closest_idx = 0
            min_dist = float('inf')
            for i, pt in enumerate(unvisited):
                dist = (pt[0] - current_pt[0])**2 + (pt[1] - current_pt[1])**2
                if dist < min_dist:
                    min_dist = dist
                    closest_idx = i
            
            next_pt = unvisited.pop(closest_idx)
            ordered_pixels.append(next_pt)
            current_pt = next_pt

        # Downsample: We don't need 5,000 waypoints. Take every 20th pixel.
        waypoints = ordered_pixels[::20]
        # Ensure the final point is always included
        if waypoints[-1] != ordered_pixels[-1]:
            waypoints.append(ordered_pixels[-1])

        # 4. Convert Image Pixels to Gazebo Meters
        map_height = img.shape[0]
        gazebo_waypoints = []
        for y, x in waypoints:
            gz_x = self.origin_x + (x * self.resolution)
            v_from_bottom = map_height - y
            gz_y = self.origin_y + (v_from_bottom * self.resolution)
            gazebo_waypoints.append((gz_x, gz_y))

        # 5. Build and Send the RMF Message
        robot_name = "TinyRobot1" # Change this if you want a different robot
        path_req = PathRequest()
        path_req.fleet_name = "fleet1"
        path_req.robot_name = robot_name
        path_req.task_id = "png_hardcode_override"

        for gx, gy in gazebo_waypoints:
            loc = Location()
            loc.x = float(gx)
            loc.y = float(gy)
            loc.yaw = 0.0
            loc.level_name = "B1"
            path_req.path.append(loc)

        self.path_publisher.publish(path_req)
        self.get_logger().info(f"✅ BOOM! Hardcoded PNG route dispatched directly to {robot_name}!")

def main(args=None):
    rclpy.init(args=args)
    node = PngFollower()
    # It runs once and shuts down since it's just reading an image
    rclpy.spin_once(node, timeout_sec=2.0)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == "__main__":
    main()
