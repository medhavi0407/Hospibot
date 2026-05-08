#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
import numpy as np
import cv2
import heapq
import json
import math
from scipy.ndimage import distance_transform_edt
from scipy.interpolate import splprep, splev
from std_msgs.msg import String
from geometry_msgs.msg import Twist, TransformStamped
from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data
from tf2_ros import TransformBroadcaster

class SmartPlanner(Node):
    def __init__(self):
        super().__init__("smart_planner")
        
        # Confirmed from your YAML output
        self.map_origin_x = -14.6
        self.map_origin_y = -37.1
        self.map_resolution = 0.05
        
        self.subscription = self.create_subscription(String, "/route_request", self.route_callback, 10)
        self.complete_pub = self.create_publisher(String, "/robot_completed", 10)

        self.cmd_pubs = {}
        self.odom_subs = {}
        self.active_paths = {}
        self.tf_broadcaster = TransformBroadcaster(self)

        # 🚀 AUTO-DETECT GPS OFFSETS
        self.spawn_offsets = {
            "TinyRobot1": (0.0, 3.5),   
            "TinyRobot2": (0.0, 1.5),   
            "TinyRobot3": (4.5, 3.5)    
        }
        self.detected_offsets = {}

        for r in ["TinyRobot1", "TinyRobot2", "TinyRobot3"]:
            self.cmd_pubs[r] = self.create_publisher(Twist, f"/fleet1/{r}/cmd_vel", 10)
            self.odom_subs[r] = self.create_subscription(
                Odometry, f"/fleet1/{r}/odometry", 
                lambda msg, rname=r: self.odom_callback(msg, rname), 
                qos_profile_sensor_data)

        # 🚀 THE PHANTOM MAP FIX: Loading the correct 2Dpgm_hospital.pgm
        image_path = "/home/anmol2710/Desktop/ros2_ws/src/path_planner/path_planner/2Dpgm_hospital.pgm"
        self.original_map = cv2.imread(image_path, cv2.IMREAD_GRAYSCALE)
        
        if self.original_map is None:
            self.get_logger().error(f"❌ CRITICAL ERROR: Could not find {image_path}!")
            return
        
        # --- THE WALL COLLISION FIX (ADJUSTED FOR NARROW DOORS) ---
        _, temp_map = cv2.threshold(self.original_map, 50, 1, cv2.THRESH_BINARY)
        
        # We use a 5x5 erosion kernel. This shrinks the "free space" slightly
        # to stop wall-grazing but leaves narrow doorways wide open.
        inflation_kernel = np.ones((5, 5), np.uint8)
        self.binary_map = cv2.erode(temp_map.astype(np.uint8), inflation_kernel, iterations=1)
        # ------------------------------
        
        self.get_logger().info("✅ TRUE MAP LOADED. WALL FORCEFIELDS ACTIVE. Ready for deployment.")

    def get_nearest_free_pixel(self, px):
        x, y = px
        if not (0 <= x < self.binary_map.shape[1] and 0 <= y < self.binary_map.shape[0]): return px
        if self.binary_map[y, x] == 1: return px  
        for r in range(1, 30):  
            for dy in range(-r, r + 1):
                for dx in range(-r, r + 1):
                    nx, ny = x + dx, y + dy
                    if 0 <= nx < self.binary_map.shape[1] and 0 <= ny < self.binary_map.shape[0]:
                        if self.binary_map[ny, nx] == 1: return (nx, ny)
        return px

    def route_callback(self, msg):
        data = json.loads(msg.data)
        robot_name = data["robot_name"]
        
        start_px = self.convert_meters_to_pixel(data["start_x"], data["start_y"])
        goal_px = self.convert_meters_to_pixel(data["goal_x"], data["goal_y"])

        start_px = self.get_nearest_free_pixel(start_px)
        goal_px = self.get_nearest_free_pixel(goal_px)

        path = self.run_a_star(start_px, goal_px)

        if path:
            smoothed = self.bezier_curve_smoothing(path, 100, 50)
            waypoints = self.get_adaptive_waypoints_pixel(smoothed, 3000, 15)
            self.active_paths[robot_name] = self.convert_to_gazebo2(waypoints)
            self.get_logger().info(f"✅ Safe, wall-clear route generated for {robot_name}.")
        else:
            self.get_logger().error(f"❌ PATH FAILED. Coordinates blocked on new map.")

    def get_yaw_from_quat(self, q):
        siny_cosp = 2 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1 - 2 * (q.y * q.y + q.z * q.z)
        return math.atan2(siny_cosp, cosy_cosp)

    def odom_callback(self, msg, robot_name):
        raw_x = msg.pose.pose.position.x
        raw_y = msg.pose.pose.position.y

        # 🚀 AUTO-DETECT GPS OFFSET ON FIRST TICK
        if robot_name not in self.detected_offsets:
            expected_x, expected_y = self.spawn_offsets.get(robot_name, (0.0, 0.0))
            if abs(raw_x - expected_x) < 1.0 and abs(raw_y - expected_y) < 1.0:
                self.detected_offsets[robot_name] = (0.0, 0.0)
                self.get_logger().info(f"🌍 {robot_name} is using Global GPS. Sync perfect.")
            else:
                self.detected_offsets[robot_name] = (expected_x - raw_x, expected_y - raw_y)
                self.get_logger().info(f"📍 {robot_name} is using Relative GPS. Calibrated offset.")

        off_x, off_y = self.detected_offsets[robot_name]
        curr_x = raw_x + off_x
        curr_y = raw_y + off_y
        curr_yaw = self.get_yaw_from_quat(msg.pose.pose.orientation)

        # Broadcast corrected TF
        t = TransformStamped()
        t.header.stamp = self.get_clock().now().to_msg()
        t.header.frame_id = 'map'
        t.child_frame_id = f'{robot_name}/base_link'
        t.transform.translation.x = curr_x
        t.transform.translation.y = curr_y
        t.transform.translation.z = 0.0
        t.transform.rotation = msg.pose.pose.orientation
        self.tf_broadcaster.sendTransform(t)

        if robot_name not in self.active_paths or len(self.active_paths[robot_name]) == 0: return 

        target_x, target_y = self.active_paths[robot_name][0]
        dx = target_x - curr_x
        dy = target_y - curr_y
        dist = math.hypot(dx, dy)

        if dist < 0.25:
            self.active_paths[robot_name].pop(0)
            if len(self.active_paths[robot_name]) == 0:
                self.get_logger().info(f"🏁 {robot_name} REACHED DESTINATION!")
                tw = Twist()
                self.cmd_pubs[robot_name].publish(tw)
                comp_msg = String()
                comp_msg.data = robot_name
                self.complete_pub.publish(comp_msg)
            return

        target_yaw = math.atan2(dy, dx)
        yaw_diff = target_yaw - curr_yaw
        
        while yaw_diff > math.pi: yaw_diff -= 2*math.pi
        while yaw_diff < -math.pi: yaw_diff += 2*math.pi

        tw = Twist()
        
        # Active PID steering
        if abs(yaw_diff) > 0.25:
            tw.linear.x = 0.0
            tw.angular.z = 1.0 if yaw_diff > 0 else -1.0
        else:
            tw.linear.x = 0.4
            tw.angular.z = 2.0 * yaw_diff

        self.cmd_pubs[robot_name].publish(tw)

    def run_a_star(self, start, goal):
        dist_map = distance_transform_edt(self.binary_map == 1)
        grid = self.binary_map
        open_list = []
        closed_set = set()
        came_from = {}
        g_score = {start: 0}
        def heuristic(a, b): return abs(a[0] - b[0]) + abs(a[1] - b[1])

        f_score = {start: heuristic(start, goal)}
        heapq.heappush(open_list, (f_score[start], start))

        while open_list:
            _, current = heapq.heappop(open_list)
            if current == goal:
                path = []
                while current in came_from:
                    path.append(current)
                    current = came_from[current]
                path.reverse()
                return path
            closed_set.add(current)
            x, y = current
            neighbors = [((x-1,y),1), ((x+1,y),1), ((x,y-1),1), ((x,y+1),1), ((x-1,y-1),1.4), ((x+1,y-1),1.4), ((x-1,y+1),1.4), ((x+1,y+1),1.4)]
            for (nx, ny), move_cost in neighbors:
                if 0 <= nx < grid.shape[1] and 0 <= ny < grid.shape[0] and grid[ny, nx] == 1:
                    dist_to_wall = dist_map[ny, nx]
                    penalty = (30.0 - dist_to_wall) * 10.0 if dist_to_wall < 30.0 else 0.0
                    step_cost = move_cost + penalty
                    if (nx, ny) in closed_set: continue
                    tentative_g = g_score[current] + step_cost
                    if (nx, ny) not in g_score or tentative_g < g_score[(nx, ny)]:
                        came_from[(nx, ny)] = current
                        g_score[(nx, ny)] = tentative_g
                        f_score[(nx, ny)] = tentative_g + heuristic((nx, ny), goal)
                        heapq.heappush(open_list, (f_score[(nx, ny)], (nx, ny)))
        return []

    def bezier_curve_smoothing(self, path, num_points, smoothness):
        if len(path) < 3: return path
        x, y = zip(*path)
        tck, _ = splprep([x, y], s=smoothness)
        u = np.linspace(0, 1, num_points)
        smooth_x, smooth_y = splev(u, tck)
        return list(zip(smooth_x.astype(int), smooth_y.astype(int)))
        
    def get_adaptive_waypoints_pixel(self, path, distance=300, angle_threshold=30):
        waypoints = [path[0]]
        accumulated_distance = 0
        for i in range(1, len(path) - 1):
            prev, curr, next_pt = waypoints[-1], path[i], path[i + 1]
            segment_distance = np.linalg.norm(np.array(curr) - np.array(prev))
            v1, v2 = np.array(curr) - np.array(prev), np.array(next_pt) - np.array(curr)
            
            # --- THE MATH CRASH FIX ---
            norm_product = np.linalg.norm(v1) * np.linalg.norm(v2)
            if norm_product == 0: continue
            cosine_val = np.dot(v1, v2) / norm_product
            # np.clip forces the value between -1 and 1 to prevent arccos crashing
            angle = np.degrees(np.arccos(np.clip(cosine_val, -1.0, 1.0)))
            # --------------------------

            if accumulated_distance + segment_distance >= distance or angle > angle_threshold:
                waypoints.append(curr)
                accumulated_distance = 0
            else:
                accumulated_distance += segment_distance
        waypoints.append(path[-1])
        return waypoints

    def convert_to_gazebo2(self, waypoints):
        return [(self.map_origin_x + (wp[0] * self.map_resolution), self.map_origin_y + ((self.binary_map.shape[0] - wp[1]) * self.map_resolution)) for wp in waypoints]
        
    def convert_meters_to_pixel(self, gz_x, gz_y):
        u = int((gz_x - self.map_origin_x) / self.map_resolution)
        v = self.binary_map.shape[0] - int((gz_y - self.map_origin_y) / self.map_resolution)
        return (u, v)

def main(args=None):
    rclpy.init(args=args)
    node = SmartPlanner()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == "__main__":
    main()
