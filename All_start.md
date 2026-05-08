     
****************Launch two fleets at once**************************
[Compile if needed]
source /opt/ros/jazzy/setup.bash
cd dolly_ws/
colcon build --symlink-install

source /opt/ros/jazzy/setup.bash
cd dolly_ws/
source ./install/setup.bash
ros2 launch dolly_gazebo multi_fleet.launch.xml map_name:=dolly_empty

****************Launch one fleet with 4 robots**************************
[For dolly_movebase client paste Search2D (python code) folder in install space]
pip install PSpincalc --break-system-package
[For a new fleet (if it has diffirent sensors/topics) modify the generate_ros_gz_yaml.py according to gazebo topics]
[see clock sync in ros and gazebo]

********************* [GAzebo commands]**********************************
gz topic -i -t /model/fleet1_TinyRobot1/odometry
gz topic -e -t /model/fleet1_TinyRobot1/odometry
gz topic -l
gz sim abc.sdf


********************Send destination/goal*********
source /opt/ros/jazzy/setup.bash
cd dolly_ws/
source ./install/setup.bash

ros2 topic pub fleet1/dolly2/goal geometry_msgs/Pose '{position:{x: 15 ,y: 5,z: 0}}'

*****************Send goal Through SERVER*********************************

ros2 run ff_examples_ros2 send_destination_request.py -f FLEET_NAME -r ROBOT_NAME -x 1.725 -y -0.39 --yaw 0.0 -i UNIQUE_TASK_ID

// uses default destination
ros2 run fleet_server send_destination_request

ros2 run fleet_server send_destination_request -f fleet1 -r dolly1 -x 1.725 -y -0.39 --yaw 0.0 -i 123467

// uses default path
ros2 run fleet_server send_path_request

ros2 run fleet_server send_path_request -f fleet1 -r dolly1 -i 1 -p '[{"x": 11.566947, "y": -11.20584, "yaw": -1.56, "level_name": "L1"},{"x": 5.55, "y": -5.3, "yaw": -1.56, "level_name": "L1"}]'


************[To start A* PAth planner]********************
 # this generates waypoints    and then second command will convert them to path request and publish to path topic  (currently for fixed world and map image)
ros2 run path_planner AStarPlanner --ros-args -p start_x:=100 -p start_y:=100 -p goal_x:=700 -p goal_y:=500 
ros2 run path_planner waypoints_to_path


************To start soss********************
***********Use new version of it called integration-service***************

soss is not running now better use new version of it called integration-service.

source /opt/ros/jazzy/setup.bash
colcon build --symlink-install

cd ~/integrate_workspace
. ./install/setup.bash
integration-service yamls/my_fleet.yaml

The above ".yaml" file uses rmf_fleet_msgs so also need to source that, these are put in dolly_ws So:

cd ~/dolly_ws/
. ./install/setup.bash
--------------------------------------------------------------
Added own msgs to be suppoted by soss (now called integration-service) as follows:

is_ros2_rosidl_mix(
    PACKAGES ${MIX_ROS_PACKAGES_LIST}
    PACKAGES rmf_fleet_msgs
    MIDDLEWARES ros2
)

in file CMakeLists.txt of package is-ros2-mix-generator


