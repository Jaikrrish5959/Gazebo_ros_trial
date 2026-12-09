#!/usr/bin/env bash
# RUN ON THE ROBOT (Raspberry Pi, Ubuntu 24.04 + ROS 2 Jazzy) - motors, odometry, LiDAR, TF.
export TURTLEBOT3_MODEL=burger
export LDS_MODEL=${LDS_MODEL:-LDS-01}   # LDS-01 or LDS-02, check the sticker on your LiDAR
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-30}
source /opt/ros/jazzy/setup.bash
ros2 launch turtlebot3_bringup robot.launch.py
