import os
import yaml
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, LogInfo
from launch.substitutions import LaunchConfiguration
from ament_index_python.packages import get_package_share_directory

def generate_yaml(context, *args, **kwargs):
    """Dynamically generate a YAML configuration for ros_gz_bridge based on the number of robots."""
    
    num_robots = int(LaunchConfiguration('num_robots').perform(context))  # Extract resolved value
    fleet_name = LaunchConfiguration('fleet_name').perform(context)  # Extract fleet name from input
    robot_base_name = LaunchConfiguration('robot_name').perform(context)  # Extract robot base name from input
    
    # Prepare a list of topic mappings
    bridge_config = []

    for i in range(1, num_robots + 1):
        robot_name = f"{robot_base_name}{i}"
        bridge_config.append({
            "gz_topic_name": f"/model/{fleet_name}_{robot_name}/odometry",
            "ros_topic_name": f"/{fleet_name}/{robot_name}/odometry",
            "ros_type_name": "nav_msgs/msg/Odometry",
            "gz_type_name": "gz.msgs.Odometry",
            "direction": "BIDIRECTIONAL"
        })
        bridge_config.append({
            "gz_topic_name": f"/model/{fleet_name}_{robot_name}/cmd_vel",
            "ros_topic_name": f"/{fleet_name}/{robot_name}/cmd_vel",
            "ros_type_name": "geometry_msgs/msg/Twist",
            "gz_type_name": "gz.msgs.Twist",
            "direction": "BIDIRECTIONAL"
        })

    # Get the package path and write YAML file
    config_dir = os.path.join(get_package_share_directory("dolly_gazebo"), "config")
    os.makedirs(config_dir, exist_ok=True)
    config_file_path = os.path.join(config_dir, f"generated_bridge_config_{fleet_name}.yaml")

    with open(config_file_path, 'w') as yaml_file:
        yaml.dump(bridge_config, yaml_file, default_flow_style=False)

    return [LogInfo(msg=f"Generated ROS-GZ bridge config: {config_file_path}")]

def generate_launch_description():
    """Launch description for generating YAML file dynamically."""
    return LaunchDescription([
        DeclareLaunchArgument('num_robots', default_value='3', description="Number of robots in fleet"),
        DeclareLaunchArgument('fleet_name', default_value='fleet1', description="Fleet name (e.g., fleet1, fleet2)"),
        DeclareLaunchArgument('robot_name', default_value='robot', description="Base name for robots"),
        OpaqueFunction(function=generate_yaml)  # Generates the YAML file before launching anything
    ])

