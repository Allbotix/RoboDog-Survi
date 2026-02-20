#!/bin/bash
# Go2 Control Hub - Full launch script
# Sources all required workspaces and launches the system

echo "=== Go2 Control Hub ==="
echo "Setting up ROS2 environment..."

source /opt/ros/foxy/setup.bash
source $HOME/unitree_ros2/cyclonedds_ws/install/setup.bash
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export CYCLONEDDS_URI="$HOME/cyclonedds_ws/cyclonedds.xml"
source $HOME/ros2_ws/install/setup.bash

echo "Launching Go2 Control Hub..."
echo "Web UI will be available at http://localhost:8080"
echo ""

ros2 launch go2_control_hub go2_hub.launch.py "$@"
