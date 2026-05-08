#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
import numpy as np
import cv2
import heapq
import json
from scipy.ndimage import distance_transform_edt
from scipy.interpolate import splprep, splev
from std_msgs.msg import String
from rmf_fleet_msgs.msg import Location, PathRequest

class SmartPlanner(Node):
    def __init__(self):
        super().__init__("smart_planner")
        
        # 1. Publish final path to the Fleet Server
        self.path_publisher = self.create_publisher(PathRequest, "robot_path_requests", 10)
        
        # 2. Subscribe to the Auction Algorithm
        self.subscription = self.create_subscription(String, "/route_request", self.route_callback, 10)

        # 3. Load Map automatically
        image_path = "/home/anmol2710/Desktop/ros2_ws/src/path_planner/path_planner/2Dpgm_hospital.pgm"
        self.original_map = cv2.imread(image_path, cv2.IMREAD_GRAYSCALE)
        if self.original_map is None:
            self.get_logger().error(f"Failed to load map: {image_path}")
            return
        
        _, self.binary_map = cv2.threshold(self.original_map, 50, 1, cv2.THRESH_BINARY)
        self.get_logger().info("✅ Smart A* Navigation Manager Online. Waiting for Auction winners...")

    def route_callback(self, msg):
        data = json.loads(msg.data)
        robot_name = data["robot_name"]
        
        self.get_logger().info(f"🛰️ Pathing {robot_name} from ({data['start_x']:.1f}, {data['start_y']:.1f}) to ({data['goal_x']:.1f}, {data['goal_y']:.1f})")

        start_px = self.convert_meters_to_pixel(data["start_x"], data["start_y"])
        goal_px = self.convert_meters_to_pixel(data["goal_x"], data["goal_y"])

        # Run the A* Math
        path = self.run_a_star(start_px, goal_px)

        if path:
            smoothed = self.bezier_curve_smoothing(path, 100, 50)
            waypoints = self.get_adaptive_waypoints_pixel(smoothed, 3000, 15)
            gazebo_wp = self.convert_to_gazebo2(waypoints)

            # --- 2D CUSTOM MAP GENERATOR (NO RVIZ) ---
            # Convert the original black & white map to color so we can draw red and yellow
            color_map = cv2.cvtColor(self.original_map, cv2.COLOR_GRAY2BGR)

            # Draw the path connecting the waypoints
            for i in range(len(waypoints) - 1):
                pt1 = (int(waypoints[i][0]), int(waypoints[i][1]))
                pt2 = (int(waypoints[i+1][0]), int(waypoints[i+1][1]))

                # Draw the Red Line (BGR: 0, 0, 255)
                cv2.line(color_map, pt1, pt2, (0, 0, 255), 2)
                
                # Draw the Yellow Waypoint Dot (BGR: 0, 255, 255)
                cv2.circle(color_map, pt1, 3, (0, 255, 255), -1)

            # Draw a slightly larger dot for the final destination
            final_pt = (int(waypoints[-1][0]), int(waypoints[-1][1]))
            cv2.circle(color_map, final_pt, 6, (0, 255, 255), -1)

            # Save the rendered image straight to your Desktop
            output_file = '/home/anmol2710/Desktop/latest_route.png'
            cv2.imwrite(output_file, color_map)
            self.get_logger().info(f'🗺️ VISUAL MAP GENERATED! Saved to: {output_file}')

            # Halt the script so you can open the image and look at it
            print("\n" + "="*50)
            input("🛑 MAP SAVED TO DESKTOP. Open it, review the path, then press [ENTER] here to dispatch the robot...")
            print("="*50 + "\n")
            # -----------------------------------------

            # Build the RMF message the robots understand
            path_req = PathRequest()
            path_req.fleet_name = "fleet1"
            path_req.robot_name = robot_name
            path_req.task_id = str(data.get("task_id", "manual_override"))

            for x, y in gazebo_wp:
                loc = Location()
                loc.x = float(x)
                loc.y = float(y)
                loc.yaw = 0.0
                loc.level_name = "B1"
                path_req.path.append(loc)

            self.path_publisher.publish(path_req)
            self.get_logger().info(f"✅ Route successfully dispatched to {robot_name} wheels!")
        else:
            self.get_logger().error(f"❌ No valid path found for {robot_name}!")

    def run_a_star(self, start, goal):
        dist_map = distance_transform_edt(self.binary_map == 1)
        grid = self.binary_map

        open_list = []
        closed_set = set()
        came_from = {}
        g_score = {start: 0}
        
        def heuristic(a, b):
            dx = abs(a[0] - b[0])
            dy = abs(a[1] - b[1])
            return (dx + dy) + (np.sqrt(2) - 2) * min(dx, dy)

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
            neighbors = [
                ((x - 1, y), 1.0), ((x + 1, y), 1.0), ((x, y - 1), 1.0), ((x, y + 1), 1.0),
                ((x - 1, y - 1), 1.414), ((x + 1, y - 1), 1.414), 
                ((x - 1, y + 1), 1.414), ((x + 1, y + 1), 1.414)
            ]

            for (nx, ny), move_cost in neighbors:
                if 0 <= nx < grid.shape[1] and 0 <= ny < grid.shape[0]:
                    if grid[ny, nx] == 1:
                        dist_to_wall = dist_map[ny, nx]
                        penalty = 0.0
                        if dist_to_wall < 20.0:
                            penalty = (20.0 - dist_to_wall) * 2.0
                        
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
            angle = np.degrees(np.arccos(np.dot(v1, v2) / (np.linalg.norm(v1) * np.linalg.norm(v2))))
            if accumulated_distance + segment_distance >= distance or angle > angle_threshold:
                waypoints.append(curr)
                accumulated_distance = 0
            else:
                accumulated_distance += segment_distance
        waypoints.append(path[-1])
        return waypoints

    def convert_to_gazebo2(self, waypoints, origin_x=-14.6, origin_y=-37.1, resolution=0.05):
        map_height_pixels = self.binary_map.shape[0] 
        return [
            (origin_x + (wp[0] * resolution), origin_y + ((map_height_pixels - wp[1]) * resolution))
            for wp in waypoints
        ]
        
    def convert_meters_to_pixel(self, gz_x, gz_y, origin_x=-14.6, origin_y=-37.1, resolution=0.05):
        u = int((gz_x - origin_x) / resolution)
        v_from_bottom = int((gz_y - origin_y) / resolution)
        v = self.binary_map.shape[0] - v_from_bottom
        return (u, v)

def main(args=None):
    rclpy.init(args=args)
    node = SmartPlanner()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == "__main__":
    main()
