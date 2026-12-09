#!/usr/bin/env bash
# RUN ONCE ON THE PC (Ubuntu 24.04 + ROS 2 Jazzy installed).
set -e
sudo apt update
sudo apt install -y ros-jazzy-slam-toolbox ros-jazzy-navigation2 ros-jazzy-nav2-bringup \
  ros-jazzy-nav2-map-server ros-jazzy-rviz2 ros-jazzy-turtlebot3-description
echo "Done. Use: make slam / make teleop / make save-map NAME=x"
