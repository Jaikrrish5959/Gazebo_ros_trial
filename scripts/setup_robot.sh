#!/usr/bin/env bash
# RUN ONCE ON THE ROBOT (Raspberry Pi with Ubuntu 24.04 + ROS 2 Jazzy installed).
set -e
sudo apt update
sudo apt install -y ros-jazzy-turtlebot3 ros-jazzy-turtlebot3-bringup ros-jazzy-hls-lfcd-lds-driver
sudo usermod -aG dialout "$USER"     # serial access to OpenCR (/dev/ttyACM0) and LiDAR (/dev/ttyUSB0)
grep -q TURTLEBOT3_MODEL ~/.bashrc || echo "export TURTLEBOT3_MODEL=burger" >> ~/.bashrc
echo "Done. Log out and back in (dialout group), then: make bringup"
