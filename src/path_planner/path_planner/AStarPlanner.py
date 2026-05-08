import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
import numpy as np
import cv2
import heapq
from scipy.ndimage import binary_dilation
from scipy.ndimage import distance_transform_edt
from scipy.interpolate import splprep, splev
import matplotlib.pyplot as plt
from std_msgs.msg import Float32MultiArray  # ✅ Import ROS2 message type for waypoints

class AStarPlanner(Node):
    def __init__(self):
        super().__init__("a_star_planner")
        self.waypoint_publisher = self.create_publisher(Float32MultiArray, "/waypoints", 10)

        # Declare parameters for start and goal points
        self.declare_parameter("start_x", 2)
        self.declare_parameter("start_y", 2)
        self.declare_parameter("goal_x", 7)
        self.declare_parameter("goal_y", 5)

        # Load map
        image_path = "/home/anmol2710/Desktop/ros2_ws/src/path_planner/path_planner/2Dpgm_hospital.pgm"  # Change if needed
        self.original_map = cv2.imread(image_path, cv2.IMREAD_GRAYSCALE)
        if self.original_map is None:
            self.get_logger().error(f"Failed to load map: {image_path}. Check if the file exists and is accessible.")
            return
        else:
            self.get_logger().info(f"Map {image_path} loaded successfully with shape: {self.original_map.shape}")

        # Convert to binary (gray = white, black = black)
        _, self.binary_map = cv2.threshold(self.original_map, 50, 1, cv2.THRESH_BINARY)

        # Inflate obstacles
        #self.binary_map = self.inflate_obstacles(self.binary_map, inflation_radius=17)
        #self.binary_map = self.inflate_obstacles2(self.binary_map, inflation_radius=8)

        # Get start and goal points
        start = self.convert_meters_to_pixel(float(self.get_parameter("start_x").value), float(self.get_parameter("start_y").value))
        goal = self.convert_meters_to_pixel(float(self.get_parameter("goal_x").value), float(self.get_parameter("goal_y").value))
            
        self.get_logger().info(f"Received Start: {start}, Goal: {goal}")

        # Run A* path planning
        path = self.run_a_star(start, goal)

        if path:
            smoothed_path = self.bezier_curve_smoothing(path, num_points=100, smoothness=50)
            waypoints = self.get_adaptive_waypoints_pixel(smoothed_path, distance=3000, angle_threshold=15)
            #waypoints = self.get_adaptive_waypoints(smoothed_path, distance_meters=500.0, angle_threshold=30)
            gazebo_waypoints = self.convert_to_gazebo2(waypoints, origin_x=-14.6, origin_y=-37.1, resolution=0.05)
            #self.visualize_path_and_waypoints(self.original_map, smoothed_path, waypoints)
            #self.visualize_costmap( path, start, goal)

            # ✅ Print and publish waypoints
            waypoint_msg = Float32MultiArray()
            waypoint_msg.data = [coord for wp in gazebo_waypoints for coord in wp]  # Flatten list of tuples
            self.waypoint_publisher.publish(waypoint_msg)

            self.get_logger().info("✅ Waypoints published to /waypoints:")
            for i, (x, y) in enumerate(gazebo_waypoints):
                self.get_logger().info(f"Waypoint {i}: Gazebo (x, y) = ({x:.2f}, {y:.2f})")

        else:
            self.get_logger().warn("No valid path found!")

    def inflate_obstacles(self, binary_map, inflation_radius):
        """Inflate obstacles to maintain safe distance."""
        structure = np.ones((inflation_radius * 2 + 1, inflation_radius * 2 + 1))
        inflated_map = binary_dilation(binary_map == 0, structure).astype(np.uint8)
        return 1 - inflated_map  # Convert back to binary format

    def inflate_obstacles2(self, binary_map, inflation_radius):
        # 1. Create a circular mask instead of a square
        y, x = np.ogrid[-inflation_radius : inflation_radius + 1, 
                    -inflation_radius : inflation_radius + 1]
        # This formula ensures we only keep pixels within the radius
        circular_structure = x**2 + y**2 <= inflation_radius**2
    
        # 2. Perform dilation on the obstacles
        # Assuming 0 = obstacle, 1 = free space
        is_obstacle = (binary_map == 0)
        inflated_obstacles = binary_dilation(is_obstacle, structure=circular_structure)
    
        # 3. Return: 0 for obstacle, 1 for free
        return (1 - inflated_obstacles).astype(np.uint8)

    def run_a_star(self, start, goal):
        """
        Runs A* with a soft-cost penalty based on distance to obstacles.
        'start' and 'goal' are (u, v) pixel coordinates.
        """
        
        # 1. GENERATE DISTANCE MAP
        # This calculates the distance from every pixel to the nearest obstacle (0).
        # We want to know how far '1' (free space) pixels are from '0' (walls).
        dist_map = distance_transform_edt(self.binary_map == 1)

        class AStar:
            def __init__(self, grid, dist_map, start, goal):
                self.grid = grid
                self.dist_map = dist_map
                self.start = start
                self.goal = goal
                
                self.open_list = []
                self.closed_set = set()
                self.came_from = {}
                
                # g_score: cost from start to current node
                self.g_score = {start: 0}
                # f_score: estimated total cost (g + h)
                self.f_score = {start: self.heuristic(start, goal)}
                
                heapq.heappush(self.open_list, (self.f_score[start], start))

            def heuristic(self, a, b):
                """Octile distance is more accurate for 8-connected grids."""
                dx = abs(a[0] - b[0])
                dy = abs(a[1] - b[1])
                return (dx + dy) + (np.sqrt(2) - 2) * min(dx, dy)

            def get_neighbors(self, node):
                x, y = node
                # 8-connectivity: (neighbor_pos, movement_cost)
                neighbors = [
                    ((x - 1, y), 1.0), ((x + 1, y), 1.0), ((x, y - 1), 1.0), ((x, y + 1), 1.0),
                    ((x - 1, y - 1), 1.414), ((x + 1, y - 1), 1.414), 
                    ((x - 1, y + 1), 1.414), ((x + 1, y + 1), 1.414)
                ]
                
                valid_neighbors = []
                for (nx, ny), move_cost in neighbors:
                    # Boundary check
                    if 0 <= nx < self.grid.shape[1] and 0 <= ny < self.grid.shape[0]:
                        # Hard obstacle check (must be free space)
                        if self.grid[ny, nx] == 1:
                            
                            # --- SOFT COST CALCULATION ---
                            dist_to_wall = self.dist_map[ny, nx]
                            
                            # safety_threshold: distance in pixels where penalty starts (e.g., 12px = 60cm)
                            safety_threshold = 20.0 
                            penalty = 0.0
                            
                            if dist_to_wall < safety_threshold:
                                # Linear penalty: highest at wall, 0 at safety_threshold
                                # This pushes the robot to the middle of corridors
                                penalty = (safety_threshold - dist_to_wall) * 2.0
                            
                            # Total cost of this step
                            step_cost = move_cost + penalty
                            valid_neighbors.append(((nx, ny), step_cost))
                            
                return valid_neighbors

            def reconstruct_path(self, current):
                path = []
                while current in self.came_from:
                    path.append(current)
                    current = self.came_from[current]
                path.reverse()
                return path

            def search(self):
                while self.open_list:
                    # Pop the node with the lowest f_score
                    _, current = heapq.heappop(self.open_list)

                    if current == self.goal:
                        return self.reconstruct_path(current)

                    self.closed_set.add(current)

                    for neighbor, step_cost in self.get_neighbors(current):
                        if neighbor in self.closed_set:
                            continue

                        tentative_g_score = self.g_score[current] + step_cost

                        if neighbor not in self.g_score or tentative_g_score < self.g_score[neighbor]:
                            self.came_from[neighbor] = current
                            self.g_score[neighbor] = tentative_g_score
                            self.f_score[neighbor] = tentative_g_score + self.heuristic(neighbor, self.goal)
                            heapq.heappush(self.open_list, (self.f_score[neighbor], neighbor))

                return [] # No path found

        # Execute search
        return AStar(self.binary_map, dist_map, start, goal).search()

    def bezier_curve_smoothing(self, path, num_points, smoothness):
        """Smooths path using a Bezier curve."""
        if len(path) < 3:
            return path
        x, y = zip(*path)
        tck, _ = splprep([x, y], s=smoothness)
        u = np.linspace(0, 1, num_points)
        smooth_x, smooth_y = splev(u, tck)
        return list(zip(smooth_x.astype(int), smooth_y.astype(int)))
        
    def get_adaptive_waypoints_pixel(self, path, distance=300, angle_threshold=30):
        """Extracts waypoints based on distance and sharp turns."""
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
           
    def get_adaptive_waypoints(self, path, distance_meters, angle_threshold):
        """Extracts waypoints based on physical distance and sharp turns.
        
        Parameters (in meters):
            distance_meters: minimum distance before adding a waypoint.
            angle_threshold: if the turn angle exceeds this (degrees), a waypoint is added.
        
        The path is given in pixel coordinates.
        """
        if not path:
            return []

        # Get pixel dimensions and compute scaling factors (based on your convert_to_gazebo function)
        map_width_pixels = self.binary_map.shape[1]
        map_height_pixels = self.binary_map.shape[0]
        
        # Gazebo world boundaries (given your mapping): x: 10 to -10, y: 10 to -10
        meters_per_pixel_x = 20 / map_width_pixels
        meters_per_pixel_y = 20 / map_height_pixels
        avg_scale = (meters_per_pixel_x + meters_per_pixel_y) / 2.0  # average scale (m/pixel)

        waypoints = [path[0]]
        accumulated_distance_meters = 0.0

        for i in range(1, len(path) - 1):
            prev, curr, next_pt = waypoints[-1], path[i], path[i + 1]
            
            # Compute Euclidean distance (in pixels) and convert to meters
            segment_distance_pixels = np.linalg.norm(np.array(curr) - np.array(prev))
            segment_distance_meters = segment_distance_pixels * avg_scale

            # Compute angle between vectors (dimensionless)
            v1 = np.array(curr) - np.array(prev)
            v2 = np.array(next_pt) - np.array(curr)
            norm_v1 = np.linalg.norm(v1)
            norm_v2 = np.linalg.norm(v2)
            if norm_v1 == 0 or norm_v2 == 0:
                angle = 0
            else:
                cos_angle = np.dot(v1, v2) / (norm_v1 * norm_v2)
                cos_angle = max(min(cos_angle, 1), -1)
                angle = np.degrees(np.arccos(cos_angle))

            # If the accumulated distance (in meters) plus this segment exceeds the distance threshold or a sharp turn occurs, add a waypoint.
            if (accumulated_distance_meters + segment_distance_meters) >= distance_meters or angle > angle_threshold:
                waypoints.append(curr)
                accumulated_distance_meters = 0.0
            else:
                accumulated_distance_meters += segment_distance_meters

        waypoints.append(path[-1])
        return waypoints

    def convert_to_gazebo2(self, waypoints, origin_x=-14.6, origin_y=-37.1, resolution=0.05):
        """
        Converts a list of pixel coordinates [(u1, v1), (u2, v2)...] to 
        Gazebo world coordinates [(x1, y1), (x2, y2)...] in meters.
    
        Args:
        waypoints: List of tuples (u, v) from A* (Top-Left origin)
        origin_x: The 'origin' value from your YAML [0]
        origin_y: The 'origin' value from your YAML [1]
        resolution: Meters per pixel (e.g., 0.05)
        """
        # Get image height to handle the Y-axis flip
        # In OpenCV/PIL: shape[0] is Height, shape[1] is Width
        map_height_pixels = self.binary_map.shape[0] 

        gazebo_waypoints = []

        for wp in waypoints:
            u = wp[0]  # Horizontal pixel
            v = wp[1]  # Vertical pixel (from Top-Left)

         # 1. Reverse the Y-flip: 
         # Convert Top-Left V to Bottom-Left V
            v_from_bottom = map_height_pixels - v

            # 2. Convert to meters:
            # We multiply by resolution and add the offset (origin)
            gz_x = origin_x + (u * resolution)
            gz_y = origin_y + (v_from_bottom * resolution)

            gazebo_waypoints.append((gz_x, gz_y))

        return gazebo_waypoints
        
    def convert_meters_to_pixel(self, gz_x, gz_y, origin_x=-14.6, origin_y=-37.1, resolution=0.05):
        """
        Converts Gazebo world coordinates (meters) to image pixel coordinates (u, v).
        
        Args:
            gz_x: Robot X in Gazebo (meters)
            gz_y: Robot Y in Gazebo (meters)
            origin_x: YAML origin[0]
            origin_y: YAML origin[1]
            resolution: YAML resolution (meters/pixel)
            
        Returns:
            (u, v): A tuple of integers representing the pixel location
        """
        # 1. Calculate raw pixels from the bottom-left map origin
        u = int((gz_x - origin_x) / resolution)
        v_from_bottom = int((gz_y - origin_y) / resolution)
        
        # 2. Get image height to perform the Y-flip
        # In OpenCV/Numpy, shape[0] is the Height
        map_height_pixels = self.binary_map.shape[0]
        
        # 3. Flip Y for Top-Left origin (Image standard)
        v = map_height_pixels - v_from_bottom
        
        return (u, v)

    def convert_to_gazebo(self, waypoints):
        """Converts pixel coordinates to Gazebo world coordinates using a top-left mapping,
        with swapped axes (pixel x becomes Gazebo y, and pixel y becomes Gazebo x).
        
        Maps:
            Pixel (0,0)  -> Gazebo (10,10)
            Pixel (W,H)  -> Gazebo (-10,-10)
        """
        
        # Get pixel dimensions
        map_width_pixels = self.binary_map.shape[1]
        map_height_pixels = self.binary_map.shape[0]

        # Define Gazebo world boundaries (meters)
        world_x_max = 10
        world_x_min = -10
        world_y_max = 10
        world_y_min = -10

        # Compute scaling factors (meters per pixel)
        meters_per_pixel_x = (world_x_max - world_x_min) / map_width_pixels
        meters_per_pixel_y = (world_y_max - world_y_min) / map_height_pixels

        # Convert pixel waypoints to Gazebo coordinates with swapped axes:
        # Use pixel y for Gazebo x, and pixel x for Gazebo y.
        gazebo_waypoints = [
            (
                world_x_max - (wp[1] * meters_per_pixel_y),  # pixel y --> Gazebo x
                world_y_max - (wp[0] * meters_per_pixel_x)   # pixel x --> Gazebo y
            )
            for wp in waypoints
        ]

        return gazebo_waypoints

    def visualize_path_and_waypoints(self, map_img, path, waypoints):
        """Visualizes the full path and waypoints on the given map image.
        
        Parameters:
            map_img: Grayscale image (NumPy array) of the original map.
            path: List of (x, y) pixel coordinates representing the smoothed path.
            waypoints: List of (x, y) pixel coordinates representing the adaptive waypoints.
        """
        # Convert the grayscale map to a BGR image for visualization
        vis_img = cv2.cvtColor(map_img.copy(), cv2.COLOR_GRAY2BGR)
        
        # Draw the full path as red lines
        for i in range(len(path) - 1):
            pt1 = (int(path[i][0]), int(path[i][1]))
            pt2 = (int(path[i+1][0]), int(path[i+1][1]))
            cv2.line(vis_img, pt1, pt2, (0, 0, 255), 2)
        
        # Draw each waypoint as a yellow circle
        for wp in waypoints:
            center = (int(wp[0]), int(wp[1]))
            cv2.circle(vis_img, center, 5, (0, 255, 255), -1)
        
        cv2.imshow("Path and Waypoints", vis_img)
        #cv2.waitKey(1)
        cv2.waitKey(0)
        cv2.destroyAllWindows()

    def visualize_costmap(self, path, start_px, goal_px):
        """
        path: The list of (u, v) tuples returned by run_a_star
        start_px: (u, v) tuple of start
        goal_px: (u, v) tuple of goal
        """
        # 1. Re-calculate the cost map for visualization
        dist_map = distance_transform_edt(self.binary_map == 1)
        safety_threshold = 20.0
        
        # Create the penalty visualization (matching A* logic)
        penalty_map = np.zeros_like(dist_map, dtype=np.float32)
        mask = (dist_map < safety_threshold) & (self.binary_map == 1)
        penalty_map[mask] = (safety_threshold - dist_map[mask]) * 2.0

        # 2. Setup the Plot
        plt.figure(figsize=(25, 10))
        
        # Plot the cost heatmap (magma shows 'heat' near walls)
        plt.imshow(penalty_map, cmap='magma')
        plt.colorbar(label='Soft Cost Penalty')
        
        # Overlay the physical walls in semi-transparent gray
        plt.imshow(self.binary_map == 0, alpha=0.3, cmap='gray_r')

        # 3. Plot the A* Path
        if path:
            path_u = [p[0] for p in path]
            path_v = [p[1] for p in path]
            plt.plot(path_u, path_v, color='cyan', linewidth=2, label='A* Path')
            
        # 4. Mark Start and Goal
        plt.scatter(start_px[0], start_px[1], color='green', s=100, label='Start', edgecolors='white')
        plt.scatter(goal_px[0], goal_px[1], color='red', s=100, label='Goal', edgecolors='white')

        plt.title("A* Soft-Cost Navigation (Hospital World)")
        plt.legend()
        plt.show()




def main():
    rclpy.init()
    node = AStarPlanner()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == "__main__":
    main()

