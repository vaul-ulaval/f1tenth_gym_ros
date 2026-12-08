#!/usr/bin/env bash
# Rebuilds the workspace before launching the simulation so files added to the
# mounted source (e.g. new maps in maps/) are installed into the share directory.
set -e

source /opt/ros/humble/setup.bash

cd /sim_ws
colcon build --symlink-install --packages-select f1tenth_gym_ros disparity_extender

source /sim_ws/install/local_setup.bash

exec ros2 launch f1tenth_gym_ros gym_bridge_launch.py "$@"
