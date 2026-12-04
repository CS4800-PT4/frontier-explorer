#!/usr/bin/env bash
# Restarts only the EGO planner (e.g. after editing its launch params) while the sim keeps running.
pkill -f "[s]ingle_uav_gazebo.launch"; sleep 2
pkill -f "[e]go_planner_node"; pkill -f "[t]raj_server"; pkill -f "[s]tatic_transform_publisher"; sleep 1
# WS_ROOT = directory that contains this repo (same rule as jetson-runner/02_build.sh); export WS_ROOT to override
# shellcheck disable=SC1091
source "$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)/../ws_root.sh"
fe_sim_hw_guard   # stop if the drone's flight stack is running (see ws_root.sh)
source /opt/ros/humble/setup.bash
source "$WS_ROOT"/mavros_ws/install/setup.bash
source "$WS_ROOT"/ros2_ws/install/setup.bash
source "$WS_ROOT"/ego_ws/install/setup.bash
mkdir -p ~/.ego_sim/demo_logs
setsid nohup ros2 launch ego_planner single_uav_gazebo.launch.py > ~/.ego_sim/demo_logs/B_ego.log 2>&1 < /dev/null &
sleep 8
echo "planner map_size_x: $(ros2 param get /drone_0_ego_planner_node grid_map/map_size_x 2>&1)"
