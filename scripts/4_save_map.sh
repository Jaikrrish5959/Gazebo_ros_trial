#!/usr/bin/env bash
# RUN ON THE PC while SLAM is still running. Usage: ./4_save_map.sh [name]
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-30}
NAME=${1:-my_map}
DIR="$(cd "$(dirname "$0")/.." && pwd)/maps"
ros2 run nav2_map_server map_saver_cli -f "$DIR/$NAME" --ros-args -p save_map_timeout:=10000.0
echo "Saved: $DIR/$NAME.yaml + $NAME.pgm"
