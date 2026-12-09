#!/usr/bin/env bash
# RUN ON THE PC - navigate on a saved map. Usage: ./5_nav.sh [name]
# In RViz: "2D Pose Estimate" to tell it where the robot is, then "Nav2 Goal".
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-30}
cd "$(dirname "$0")/.."
NAME=${1:-my_map}
ros2 launch launch/nav.launch.py map:="$(pwd)/maps/$NAME.yaml" &
sleep 5
rviz2 -d /opt/ros/jazzy/share/nav2_bringup/rviz/nav2_default_view.rviz &
wait
