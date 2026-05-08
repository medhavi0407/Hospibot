#!/bin/bash

# Define the session name
SESSION="hospibot_fleet"

# Start a new detached tmux session
tmux new-session -d -s $SESSION

# ---------------------------------------------------------
# Window 0: Build & Launch Gazebo Fleet (With fixed model paths)
# ---------------------------------------------------------
tmux rename-window -t $SESSION:0 'Gazebo_Sim'
tmux send-keys -t $SESSION:0 'source /opt/ros/jazzy/setup.bash' C-m
tmux send-keys -t $SESSION:0 'cd ~/Desktop/ros2_ws/' C-m
# Export the exact paths to the teacher's 3D models
tmux send-keys -t $SESSION:0 'export GAZEBO_MODEL_PATH=/home/anmol2710/Desktop/ros2_ws/install/dolly_gazebo/share/dolly_gazebo/models:$GAZEBO_MODEL_PATH' C-m
tmux send-keys -t $SESSION:0 'export GZ_SIM_RESOURCE_PATH=/home/anmol2710/Desktop/ros2_ws/install/dolly_gazebo/share/dolly_gazebo/models:$GZ_SIM_RESOURCE_PATH' C-m
tmux send-keys -t $SESSION:0 'colcon build --symlink-install' C-m
tmux send-keys -t $SESSION:0 'pip3 install pspincalc --break-system-packages' C-m
tmux send-keys -t $SESSION:0 'source ./install/setup.bash' C-m
# Force the hospital map to load
tmux send-keys -t $SESSION:0 'ros2 launch dolly_gazebo multi_fleet.launch.xml map_name:=hospital' C-m

# ---------------------------------------------------------
# Window 1: A* Path Planner
# ---------------------------------------------------------
tmux new-window -t $SESSION:1 -n 'AStar_Planner'
tmux send-keys -t $SESSION:1 'source /opt/ros/jazzy/setup.bash && cd ~/Desktop/ros2_ws/ && source ./install/setup.bash' C-m
tmux send-keys -t $SESSION:1 'sleep 5 && ros2 run path_planner AStarPlanner --ros-args -p start_x:=0 -p start_y:=10 -p goal_x:=-10 -p goal_y:=-9' C-m

# ---------------------------------------------------------
# Window 2: Waypoints to Path
# ---------------------------------------------------------
tmux new-window -t $SESSION:2 -n 'Waypoints'
tmux send-keys -t $SESSION:2 'source /opt/ros/jazzy/setup.bash && cd ~/Desktop/ros2_ws/ && source ./install/setup.bash' C-m
tmux send-keys -t $SESSION:2 'sleep 7 && ros2 run path_planner waypoints_to_path' C-m

# ---------------------------------------------------------
# Window 3: Free CLI (For sending goals)
# ---------------------------------------------------------
tmux new-window -t $SESSION:3 -n 'Terminal'
tmux send-keys -t $SESSION:3 'source /opt/ros/jazzy/setup.bash && cd ~/Desktop/ros2_ws/ && source ./install/setup.bash' C-m
tmux send-keys -t $SESSION:3 'clear' C-m
tmux send-keys -t $SESSION:3 'echo "Ready! Test command: ros2 topic pub fleet1/TinyRobot2/goal geometry_msgs/Pose '"'{position:{x: 15 ,y: 5,z: 0}}'"'"' C-m

# Attach to the session so you can see it running
tmux attach-session -t $SESSION
