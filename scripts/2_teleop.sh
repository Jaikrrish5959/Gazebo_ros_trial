#!/usr/bin/env bash
# RUN ON THE PC - drive the robot: W/A/S/D and SPACE (stop). Nothing else.
# If the robot ignores commands, your TB3 build wants TwistStamped: run with  STAMPED=true
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-30}
exec python3 "$(dirname "$0")/teleop_wasd.py"
