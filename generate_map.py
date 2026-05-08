import cv2
import json
import numpy as np

# 1. File Paths (Change these if your files are named differently)
image_path = "/home/anmol2710/Desktop/ros2_ws/src/path_planner/path_planner/2Dpgm_hospital.pgm" # Or your .png file
json_path = "/home/anmol2710/Desktop/hospital_coordinates_2.json"
output_path = "/home/anmol2710/Desktop/colorful_labeled_map.png"

# 2. Map Constants (From your Gazebo world)
origin_x = -14.6
origin_y = -37.1
resolution = 0.05

def main():
    # Load the Map
    img = cv2.imread(image_path, cv2.IMREAD_GRAYSCALE)
    if img is None:
        print(f"❌ Error: Could not load image at {image_path}")
        return
        
    # Convert grayscale to color so we can paint colorful labels
    color_img = cv2.cvtColor(img, cv2.COLOR_GRAY2BGR)
    height = color_img.shape[0]

    # Load the JSON Data
    try:
        with open(json_path, 'r') as f:
            data = json.load(f)
    except Exception as e:
        print(f"❌ Error loading JSON: {e}")
        return

    print("🎨 Painting map labels...")

    # Define some cool colors (BGR format for OpenCV)
    colors = {
        "Patient": (255, 200, 0),    # Light Blue
        "Storage": (0, 165, 255),    # Orange
        "Exam": (200, 150, 255),     # Pink/Purple
        "OR": (0, 0, 255),           # Red
        "Nurse": (0, 255, 0),        # Green
        "Default": (255, 0, 0)       # Blue
    }

    # Loop through every room in the JSON
    for room_name, coords in data.get("rooms", {}).items():
        gz_x = coords["x"]
        gz_y = coords["y"]

        # Convert Gazebo meters to Image Pixels
        px_x = int((gz_x - origin_x) / resolution)
        px_y = height - int((gz_y - origin_y) / resolution)

        # Figure out what color to use based on the room name
        color = colors["Default"]
        if "Patient" in room_name or "Ward" in room_name: color = colors["Patient"]
        elif "Storage" in room_name: color = colors["Storage"]
        elif "Exam" in room_name: color = colors["Exam"]
        elif "OR" in room_name: color = colors["OR"]
        elif "Nurse" in room_name: color = colors["Nurse"]

        # Draw a filled colored circle at the coordinate
        cv2.circle(color_img, (px_x, px_y), 8, color, -1)
        
        # Add a black border to the circle so it pops
        cv2.circle(color_img, (px_x, px_y), 8, (0, 0, 0), 2)

        # Add the text label
        font = cv2.FONT_HERSHEY_SIMPLEX
        text_scale = 0.5
        text_thickness = 1
        
        # Add a black outline to the text so it is readable on any background
        cv2.putText(color_img, room_name, (px_x + 12, px_y + 5), font, text_scale, (0, 0, 0), text_thickness + 2)
        cv2.putText(color_img, room_name, (px_x + 12, px_y + 5), font, text_scale, color, text_thickness)

    # Save the final masterpiece
    cv2.imwrite(output_path, color_img)
    print(f"✅ BOOM! Colorful map saved to {output_path}")

if __name__ == "__main__":
    main()
