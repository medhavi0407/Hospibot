import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch_ros.actions import Node
from launch.substitutions import LaunchConfiguration
from ament_index_python.packages import get_package_share_directory

def launch_setup(context, *args, **kwargs):
    """Dynamically generate robot spawning and start ros_gz_bridge with YAML config."""
    
    num_robots = int(LaunchConfiguration('num_robots').perform(context))
    fleet_name = LaunchConfiguration('fleet_name').perform(context)
    model_name = LaunchConfiguration('model_name').perform(context)
    x_positions = LaunchConfiguration('x_positions').perform(context).split()
    y_positions = LaunchConfiguration('y_positions').perform(context).split()
    
    if len(x_positions) != num_robots or len(y_positions) != num_robots:
        raise ValueError("Number of x and y positions must match num_robots")
    
    robots = []
    navigation_nodes = []
    
    config_file = os.path.join(get_package_share_directory("dolly_gazebo"), "config", f"generated_bridge_config_{fleet_name}.yaml")
    
    for i in range(num_robots):
        robot_name = f"{model_name}{i+1}"
        gazebo_model_name = f"{fleet_name}_{robot_name}"
        robot_model_file = os.path.join(get_package_share_directory("dolly_gazebo"), "models", model_name, "model.sdf")

        spawn_entity = Node(
            package="ros_gz_sim",
            executable="create",
            arguments=[
                "-name", gazebo_model_name,
                "-file", robot_model_file,
                "-x", x_positions[i],
                "-y", y_positions[i],
                "-z", "0.0"
            ],
            output="screen"
        )
        robots.append(spawn_entity)

        move_base = Node(
            package="dolly_movebase",
            executable="move_base_server",
            name=f"move_base_server_{robot_name}",
            namespace=f"{fleet_name}/{robot_name}",
            output="screen"
        )
        navigation_nodes.append(move_base)

        action_client = Node(
            package="dolly_movebase",
            executable="robot_action_client",
            name=f"robot_client_{robot_name}",
            namespace=f"{fleet_name}/{robot_name}",
            arguments=[robot_name, fleet_name],
            output="screen"
        )
        navigation_nodes.append(action_client)

    ros_gz_bridge = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        name=f"ros_gz_bridge_{fleet_name}",
        arguments=["--ros-args", "-p", f"config_file:={config_file}"],
        output="screen"
    )

    return robots + [ros_gz_bridge] + navigation_nodes

def generate_launch_description():
    """Main entry point for the launch file."""
    return LaunchDescription([
        DeclareLaunchArgument('num_robots', default_value='3', description="Number of robots in fleet"),
        DeclareLaunchArgument('fleet_name', default_value='fleet1', description="Fleet name"),
        DeclareLaunchArgument('model_name', default_value='TinyRobot', description="Robot model name"),
        DeclareLaunchArgument('x_positions', default_value='0 2 4', description="Space-separated X positions"),
        DeclareLaunchArgument('y_positions', default_value='0 0 0', description="Space-separated Y positions"),
        OpaqueFunction(function=launch_setup)
    ])

