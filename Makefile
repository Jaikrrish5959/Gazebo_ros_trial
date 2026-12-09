# TurtleBot3 Burger: teleop -> SLAM -> map -> Nav2
# Usage: make <target> [NAME=office] [STAMPED=true] [LDS_MODEL=LDS-02]

NAME      ?= my_map
STAMPED   ?= false
LDS_MODEL ?= LDS-01
export STAMPED LDS_MODEL

.PHONY: help setup-robot setup-pc bringup teleop slam save-map nav

help:
	@echo "make bringup    (ON THE ROBOT) motors, odom, LiDAR"
	@echo "make teleop     keyboard driving            [STAMPED=true]"
	@echo "make slam       SLAM + RViz"
	@echo "make save-map   save map to maps/NAME.*     [NAME=office]"
	@echo "make nav        Nav2 on maps/NAME.yaml      [NAME=office]"

bringup:
	./scripts/1_robot_bringup.sh

teleop:
	./scripts/2_teleop.sh

slam:
	./scripts/3_slam.sh

save-map:
	./scripts/4_save_map.sh $(NAME)

nav:
	./scripts/5_nav.sh $(NAME)

setup-robot:
	./scripts/setup_robot.sh

setup-pc:
	./scripts/setup_pc.sh
