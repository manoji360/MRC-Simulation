# ROS 2 shortcuts. Run inside WSL from the repo root, e.g.
#   make osu
#   make osu ARGS='waypoints:="[3.0, 0.0, 3.0, 3.0]" max_speed:=0.8'
#   make demo
# The ~/mrc_ros_ws workspace is sourced for each command, so no manual `source` is needed.

SHELL := /bin/bash
WS ?= $(HOME)/mrc_ros_ws
ARGS ?=
ROS_ENV = set +u; source /opt/ros/jazzy/setup.bash && source $(WS)/install/setup.bash

.PHONY: help build osu nav2 demo test

help:
	@echo "make build   - (re)build ~/mrc_ros_ws via ros2/setup_ros2_bridge.sh"
	@echo "make osu     - launch mrc_osu_autonomy osu_autonomy.launch.py  (ARGS='key:=value ...')"
	@echo "make nav2    - OSU's Nav2 driving the Unity rover: nav2_sim.launch.py (ARGS='stow_on_nav_goal:=true')"
	@echo "make demo    - launch mrc_waypoint_demo waypoint_demo.launch.py (ARGS='key:=value ...')"
	@echo "make test    - run the plain-Python unit tests for both packages"

build:
	bash ros2/setup_ros2_bridge.sh

osu:
	$(ROS_ENV) && ros2 launch mrc_osu_autonomy osu_autonomy.launch.py $(ARGS)
	
nav2:
	$(ROS_ENV) && ros2 launch mrc_osu_autonomy nav2_sim.launch.py $(ARGS)

demo:
	$(ROS_ENV) && ros2 launch mrc_waypoint_demo waypoint_demo.launch.py $(ARGS)

test:
	python3 -m pytest -q ros2/src/mrc_waypoint_demo/test ros2/src/mrc_osu_autonomy/test
