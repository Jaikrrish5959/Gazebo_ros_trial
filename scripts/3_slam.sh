#!/usr/bin/env bash
# RUN ON THE PC - build the map. Open RViz, set Fixed Frame = map, add Map (/map) and LaserScan (/scan).
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-30}
cd "$(dirname "$0")/.."
ros2 launch launch/slam.launch.py &
sleep 3
rviz2 &
wait
