#!/usr/bin/env bash
# Smoke test: launch PX4+Gazebo+MAVROS for ~100 s, check key topics, shut down.
# WS_ROOT = directory that contains this repo (same rule as jetson-runner/02_build.sh); export WS_ROOT to override
# shellcheck disable=SC1091
source "$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)/../ws_root.sh"
fe_sim_hw_guard   # stop if the drone's flight stack is running (see ws_root.sh)
source /opt/ros/humble/setup.bash
source "$WS_ROOT"/mavros_ws/install/setup.bash
source "$WS_ROOT"/ros2_ws/install/setup.bash
source "$WS_ROOT"/ego_ws/install/setup.bash
source "$WS_ROOT"/px4_ego_ws/install/setup.bash
mkdir -p ~/.ego_sim
Q="--qos-reliability best_effort"

timeout 110 ros2 launch "$WS_ROOT"/PX4-Autopilot/launch/px4_sitl_ros2.launch.py > ~/.ego_sim/smoke.log 2>&1 &
sleep 60

echo "--- mavros odom:";  timeout 8 ros2 topic hz /mavros/local_position/odom 2>&1 | grep -m1 "average rate" || echo NO_ODOM
# PX4 1.15 (what the sim installs now) publishes vehicle_status / vehicle_local_position;
# newer PX4 adds the _v4 / _v1 suffixes. Check whichever this PX4 has.
px4_topic() { ros2 topic list 2>/dev/null | grep -m1 -xE "/fmu/out/($1)" || echo "/fmu/out/${1%%|*}"; }
ST=$(px4_topic 'vehicle_status_v4|vehicle_status'); LP=$(px4_topic 'vehicle_local_position_v1|vehicle_local_position')
echo "--- px4 status ($ST):"; timeout 8 ros2 topic echo $Q "$ST" --once 2>&1 | grep -m2 -E "arming_state|nav_state" || echo NO_STATUS
echo "--- px4 local_pos ($LP):"; timeout 8 ros2 topic echo $Q "$LP" --once 2>&1 | grep -m1 -E "^z:" || echo NO_LOCALPOS
echo "--- gz depth topics:"; gz topic -l 2>/dev/null | grep -i depth
echo "--- ros depth topics:"; ros2 topic list | grep -i depth
echo "--- /depth_camera:";  timeout 8 ros2 topic hz /depth_camera 2>&1 | grep -m1 "average rate" || echo NO_RAW_DEPTH
echo "--- /depth_camera_bestef:"; timeout 8 ros2 topic hz $Q /depth_camera_bestef 2>&1 | grep -m1 "average rate" || echo NO_DEPTH
echo "--- gz model:"; gz model --list 2>/dev/null | tail -3
echo "--- errors:"; grep -E "Traceback|process has died|\[ERROR\]" ~/.ego_sim/smoke.log | grep -v "FCU: EVENT" | head -5

wait
pgrep -af "gz sim|bin/px4 |MicroXRCEAgent|mavros_node" | grep -v pgrep || echo ALL_STOPPED
