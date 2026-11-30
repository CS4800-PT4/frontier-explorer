# shellcheck shell=bash
# Sourced by jetson_setup.sh and ../scripts/jetson_run.sh. Not meant to be run directly.
# The sim scripts use ~ for everything (~/PX4-Autopilot, ~/ros2_ws, ~/ego_ws, ...). On the Jetson,
# the drone build already uses ~/ros2_ws with an older px4_msgs (PX4 1.15), so the sim gets its own
# home folder instead. Setting HOME sends every ~ in the sim scripts there, and the drone build
# in your real home is never touched.
REAL_HOME=${REAL_HOME:-$HOME}
SIM_HOME=${SIM_HOME:-$REAL_HOME/jetson-sim}
# jetson_run.sh runs the sim from a copy of the repo, so the sim's build of
# uav_frontier_exploration (repo/install) doesn't mix with the drone's
SIM_REPO=${SIM_REPO:-$SIM_HOME/frontier-explorer}
export REAL_HOME SIM_HOME SIM_REPO
# Gazebo and RViz still need the real X login to open windows on the Jetson's monitor
export XAUTHORITY=${XAUTHORITY:-$REAL_HOME/.Xauthority}
export DISPLAY=${DISPLAY:-:0}
export ROS_LOCALHOST_ONLY=0
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
# 2 build jobs at a time: all 6 cores runs the 8 GB Orin Nano out of memory
export MAKEFLAGS=${MAKEFLAGS:--j2}
export HOME=$SIM_HOME
