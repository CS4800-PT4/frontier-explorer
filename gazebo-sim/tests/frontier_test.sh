#!/usr/bin/env bash
# Headless test of the frontier explorer (R1) in the warehouse: takes off, then flies to the
# explorer's best frontier several times in a row. Pass = the map is published, the seen area
# grows, the drone reaches all but at most one frontier goal, and every node is still running.
# Needs: bash gazebo-sim/setup/warehouse_setup.sh (done by 2_user_setup.sh).
# Usage: bash gazebo-sim/tests/frontier_test.sh [steps]     (default 5; EGO_* env vars work as in demo.sh)
# HW_PROFILE=1 (set by hw_profile_test.sh): start everything except Gazebo and PX4 through the
# hardware launch instead, with fake_zed.py standing in for the ZED, and run uav-explorer/jetson-runner/bench_check.sh.
REPO=$(cd "$(dirname "$0")/../.." && pwd)
UAV="$REPO/uav-explorer"
SIM_ROOT="$REPO/gazebo-sim"
STEPS=${1:-5}
# WS_ROOT = directory that contains this repo (same rule as jetson-runner/02_build.sh); export WS_ROOT to override
# shellcheck disable=SC1091
source "$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)/../ws_root.sh"
fe_sim_hw_guard   # stop if the drone's flight stack is running (see ws_root.sh)
source /opt/ros/humble/setup.bash
source "$WS_ROOT"/mavros_ws/install/setup.bash
source "$WS_ROOT"/ros2_ws/install/setup.bash
source "$WS_ROOT"/ego_ws/install/setup.bash
source "$WS_ROOT"/px4_ego_ws/install/setup.bash
export GZ_WORLD=default_warehouse GZ_HEADLESS=1
export EGO_INFLATION=${EGO_INFLATION:-0.4} EGO_GROUND=${EGO_GROUND:-0.3} EGO_CEIL=${EGO_CEIL:-2.5}
export EGO_DEPTH_TIMEOUT=${EGO_DEPTH_TIMEOUT:-3.0}   # rides out the ~2 s WSL stalls
if pgrep -f "[g]z sim|[b]in/px4 |[m]avros_node" >/dev/null; then
  echo "FAIL: a simulation is already running. Stop it first: bash gazebo-sim/scripts/demo_stop.sh"; exit 1
fi
if [ "$HW_PROFILE" = 1 ]; then L=~/.ego_sim/hw_profile_logs; else L=~/.ego_sim/frontier_logs; fi
rm -rf $L; mkdir -p $L
DLL_FILE=~/.ego_sim/nav_dll_act_orig
OFL_FILE=~/.ego_sim/com_of_loss_t_orig
( cd "$REPO" && colcon build --base-paths "$UAV/uav_frontier_exploration" --symlink-install --packages-select uav_frontier_exploration ) > $L/build.log 2>&1 \
  || { echo "FAIL: uav_frontier_exploration build failed (see $L/build.log)"; exit 1; }
source $REPO/install/setup.bash
xy() { timeout 5 ros2 topic echo /mavros/local_position/odom --once --field pose.pose.position 2>/dev/null | awk '/^x:/{x=$2}/^y:/{y=$2}/^z:/{z=$2}END{if(x!="")printf "%.2f %.2f %.2f",x,y,z}'; }
key() { timeout 4 ros2 topic pub -r 2 -t 3 /mode_key std_msgs/msg/String "{data: $1}" >/dev/null 2>&1; }
status() { timeout 5 ros2 topic echo /frontier/status --once --field data 2>/dev/null | head -1; }
known() { local k; for i in 1 2 3; do k=$(status | grep -oE "known_m2=[0-9.]+" | cut -d= -f2); [ -n "$k" ] && break; done; echo "$k"; }

restore_param() {  # name file
  local v; [ -s $2 ] || return 0; v=$(cat $2)
  echo "$v" | grep -qE "^-?[0-9]+(\.[0-9]+)?$" || { echo "WARNING: bad saved value for $1, dropping $2"; rm -f $2; return 0; }
  for i in 1 2 3 4 5; do
    timeout 15 ros2 param set --no-daemon /mavros/param $1 "$v" >/dev/null 2>&1
    timeout 15 ros2 param get --no-daemon /mavros/param $1 2>/dev/null | grep -qE "value is: $v$" && { rm -f $2; return 0; }
    sleep 2
  done
  echo "WARNING: could not restore $1=$v (saved in $2; the next demo/test run will retry)"
}
cleanup() {
  restore_param NAV_DLL_ACT $DLL_FILE
  restore_param COM_OF_LOSS_T $OFL_FILE
  pkill -f "[l]ib/uav_frontier_exploration/exploration_manager"; pkill -f "[r]un uav_frontier_exploration exploration_manager"; pkill -f "[l]ib/sim_frontier_exploration/sim_exploration_manager"; pkill -f "[r]un sim_frontier_exploration sim_exploration_manager"
  pkill -f "[p]x4_sitl_ros2.launch"; pkill -f "[s]ingle_uav_gazebo.launch"; pkill -f "[o]ffboard_control_test"
  pkill -9 -f "[g]z sim"; pkill -f "[m]avros_node"; pkill -f "[M]icroXRCEAgent"; pkill -f "[b]in/px4 "
  pkill -f "[e]go_planner_node"; pkill -f "[t]raj_server"; pkill -f "[d]epth_gz_bridge"; pkill -f "[p]arameter_bridge"
  pkill -f "[s]tatic_transform_publisher"
  pkill -f "[r]os2 launch .*hardware\.launch\.py"; pkill -f "[p]ython3 .*fake_zed\.py"
  pkill -f "[l]ib/uav_frontier_exploration/vision_relay"; pkill -f "[l]ib/uav_frontier_exploration/extrinsic_node"
}
trap cleanup EXIT

echo "[frontier] settings: inflation=$EGO_INFLATION ground=$EGO_GROUND ceil=$EGO_CEIL depth_timeout=$EGO_DEPTH_TIMEOUT steps=$STEPS"
SITL_LAUNCH="$WS_ROOT"/PX4-Autopilot/launch/px4_sitl_ros2.launch.py
BRIDGE_LOG=$L/D_bridge.log
EXPL_LOG=$L/E_explorer.log
if [ "$HW_PROFILE" = 1 ]; then
  # The hardware launch starts MAVROS and the XRCE agent itself, so run the sim without them
  SITL_LAUNCH=$L/px4_sitl_nolinks.launch.py
  sed -E 's/^(\s*)(mavros_start_cmd|micro_xrce_start_cmd),\s*$/\1# \2,/' \
    "$WS_ROOT"/PX4-Autopilot/launch/px4_sitl_ros2.launch.py > $SITL_LAUNCH
  [ "$(grep -cE '^\s*# (mavros_start_cmd|micro_xrce_start_cmd),\s*$' $SITL_LAUNCH)" = 2 ] \
    || { echo "FAIL: could not take MAVROS and the XRCE agent out of the SITL launch"; exit 1; }
  BRIDGE_LOG=$L/H_hw.log; EXPL_LOG=$L/H_hw.log
  # Links first, with the sim's UDP ports: PX4 SITL (1.18 beta) crashes when the XRCE agent
  # only shows up after it has booted
  ros2 launch "$UAV/hardware.launch.py" zed:=false ego:=false bridge:=false explorer:=false \
    vision:=false fcu_url:=udp://:14540@127.0.0.1:14555 xrce_args:="udp4 -p 8888" > $L/H_links.log 2>&1 &
fi
ros2 launch $SITL_LAUNCH > $L/C_px4.log 2>&1 &
sleep 45
grep -aq "Gazebo world is ready" $L/C_px4.log || { echo "FAIL: PX4 never found the Gazebo world (see $L/C_px4.log)"; exit 1; }
if [ "$HW_PROFILE" = 1 ]; then
  # Params first: MAVROS param sets time out once the whole stack is loading WSL
  echo "[frontier] waiting for MAVROS to load PX4's parameters"
  for i in $(seq 1 24); do
    sleep 5
    timeout 10 ros2 param get --no-daemon /mavros/param NAV_DLL_ACT 2>/dev/null | grep -q "value is" && break
  done
fi
# No QGC in a headless test -> PX4 refuses to arm. Turn off the GCS-loss action (cleanup restores it).
if [ ! -s $DLL_FILE ]; then
  for i in $(seq 1 10); do
    v=$(timeout 15 ros2 param get --no-daemon /mavros/param NAV_DLL_ACT 2>/dev/null | sed -nE "s/^Integer value is: (-?[0-9]+)$/\1/p")
    [ -n "$v" ] && break; sleep 3
  done
  [ -n "$v" ] || { echo "FAIL: could not read NAV_DLL_ACT (MAVROS params not ready)"; exit 1; }
  echo "$v" > $DLL_FILE
fi
ok=0
for i in $(seq 1 10); do
  timeout 20 ros2 param set --no-daemon /mavros/param NAV_DLL_ACT 0 >> $L/params.log 2>&1
  timeout 15 ros2 param get --no-daemon /mavros/param NAV_DLL_ACT 2>&1 | tee -a $L/params.log | grep -qE "value is: 0$" && { ok=1; break; }
  sleep 3
done
[ $ok = 1 ] || { echo "FAIL: could not set NAV_DLL_ACT=0 (MAVROS params not ready)"; exit 1; }
# WSL can stall ROS traffic for ~2 s (EGO logs "odom or depth lost"). PX4's sim default drops
# offboard after 1 s without a setpoint and flies home, so allow 5 s. Cleanup restores it.
if [ ! -s $OFL_FILE ]; then
  for i in 1 2 3 4 5; do
    v=$(timeout 15 ros2 param get --no-daemon /mavros/param COM_OF_LOSS_T 2>/dev/null | sed -nE "s/^(Double|Integer) value is: (-?[0-9]+(\.[0-9]+)?)$/\2/p")
    [ -n "$v" ] && break; sleep 2
  done
  [ -n "$v" ] || { echo "FAIL: could not read COM_OF_LOSS_T"; exit 1; }
  echo "$v" > $OFL_FILE
fi
ok=0
for i in $(seq 1 10); do
  timeout 20 ros2 param set --no-daemon /mavros/param COM_OF_LOSS_T 5.0 >> $L/params.log 2>&1
  timeout 15 ros2 param get --no-daemon /mavros/param COM_OF_LOSS_T 2>&1 | tee -a $L/params.log | grep -qE "value is: 5(\.0)?$" && { ok=1; break; }
  sleep 5
done
[ $ok = 1 ] || { echo "FAIL: could not set COM_OF_LOSS_T=5.0 (see $L/params.log)"; exit 1; }
if [ "$HW_PROFILE" = 1 ]; then
  python3 "$SIM_ROOT/launch/fake_zed.py" > $L/F_fake_zed.log 2>&1 &
  bash "$UAV/jetson-runner/05_capture_intrinsics.sh" /zed/zed_node/depth/camera_info $L/zed_intrinsics.yaml | tee -a $L/F_fake_zed.log
  [ "${PIPESTATUS[0]}" = 0 ] || { echo "FAIL: 05_capture_intrinsics.sh could not read the fake ZED camera_info"; exit 1; }
  # Everything else as on the drone. EGO_* are unset so EGO only gets the launch's own values.
  env -u EGO_INFLATION -u EGO_GROUND -u EGO_CEIL -u EGO_DEPTH_TIMEOUT \
  ros2 launch "$UAV/hardware.launch.py" zed:=false mavros:=false xrce:=false explorer:=true \
    intrinsics_file:=$L/zed_intrinsics.yaml max_vel:=0.8 max_acc:=1.0 \
    inflation:=$EGO_INFLATION ground:=$EGO_GROUND ceil:=$EGO_CEIL depth_timeout:=$EGO_DEPTH_TIMEOUT \
    > $L/H_hw.log 2>&1 &
else
  ros2 launch ego_planner single_uav_gazebo.launch.py > $L/B_ego.log 2>&1 &
  PYTHONUNBUFFERED=1 ros2 run px4_ego_py offboard_control_test > $L/D_bridge.log 2>&1 &
  PYTHONUNBUFFERED=1 ros2 run uav_frontier_exploration exploration_manager > $L/E_explorer.log 2>&1 &
fi
sleep 10

for i in 1 2 3 4 5 6; do   # the hardware launch can take a while to bring the explorer up
  W=$(timeout 10 ros2 topic echo /frontier/map --once --field info.width 2>/dev/null | head -1)
  [ -n "$W" ] && break; sleep 5
done
[ -n "$W" ] && [ "$W" -gt 0 ] || { echo "FAIL: /frontier/map not published (see $EXPL_LOG)"; exit 1; }
echo "[frontier] map published ($W cells wide)"

echo "[frontier] takeoff"
for try in 1 2 3; do
  key t; for i in $(seq 1 15); do sleep 2; z=$(xy | cut -d' ' -f3); awk -v z="$z" 'BEGIN{exit !(z>0.6)}' && break 2; done
done
awk -v z="$z" 'BEGIN{exit !(z>0.6)}' || { echo "FAIL: no takeoff (z=${z:-?}); check $L/C_px4.log for 'Arming denied'"; exit 1; }
sleep 3
K0=$(known)
[ -n "$K0" ] || { echo "FAIL: could not read /frontier/status after takeoff (see $EXPL_LOG)"; exit 1; }
echo "[frontier] seen after takeoff: $K0 m2"
BENCH=skipped
if [ "$HW_PROFILE" = 1 ]; then
  # The drone hovers in takeoff mode while this runs (the bridge keeps sending the hover point)
  echo "[frontier] bench check"
  ros2 topic list > $L/topics.txt 2>&1
  SIM=1 MIN_DEPTH_HZ=5 bash "$UAV/jetson-runner/bench_check.sh" 2>&1 | tee $L/bench.log
  [ "${PIPESTATUS[0]}" = 0 ] && BENCH=PASS || BENCH=FAIL
fi
# The bridge only holds offboard for ~10 s without a planner command (PX4 then reports
# "No offboard signal" and returns home), so the first frontier goal goes out right away
echo "[frontier] offboard"
for try in 1 2 3 4 5; do key o; sleep 1; grep -aqE "No command in offboard|offboard velocity" $BRIDGE_LOG && break; done
grep -aqE "No command in offboard|offboard velocity" $BRIDGE_LOG || { echo "FAIL: bridge never entered offboard"; exit 1; }

REACHED=0
for s in $(seq 1 $STEPS); do
  bash "$SIM_ROOT/scripts/frontier_go.sh" 1 2>&1 | sed "s/step 1\/1/step $s\/$STEPS/" | tee -a $L/go.log
  [ "${PIPESTATUS[0]}" = 0 ] && REACHED=$((REACHED+1))
done
K1=$(known)

ALIVE=yes
pgrep -f "[b]in/px4 " >/dev/null || ALIVE="no (PX4 died)"
pgrep -f "[e]go_planner_node" >/dev/null || ALIVE="no (planner died)"
pgrep -f "[o]ffboard_control_test" >/dev/null || ALIVE="no (offboard bridge died)"
pgrep -f "[l]ib/uav_frontier_exploration/exploration_manager" >/dev/null || ALIVE="no (exploration_manager died)"
if [ "$HW_PROFILE" = 1 ]; then
  pgrep -f "[l]ib/uav_frontier_exploration/vision_relay" >/dev/null || ALIVE="no (vision_relay died)"
  pgrep -f "[l]ib/uav_frontier_exploration/extrinsic_node" >/dev/null || ALIVE="no (extrinsic_node died)"
  pgrep -f "[m]avros_node" >/dev/null || ALIVE="no (MAVROS died)"
fi
GREW=$(awk -v a="$K0" -v b="${K1:-0}" 'BEGIN{print (b - a >= 20) ? "yes" : "no"}')
MIN=$(( STEPS > 1 ? STEPS - 1 : 1 ))
echo "[frontier] seen area: ${K0:-?} -> ${K1:-?} m2 (grew 20+ m2: $GREW)"
echo "[frontier] frontier goals reached: $REACHED/$STEPS"
echo "[frontier] all nodes still running: $ALIVE"
FS=$(grep -ac "Failsafe activated" $L/C_px4.log)
echo "[frontier] PX4 failsafes: $FS"
[ "$HW_PROFILE" = 1 ] && echo "[frontier] bench check: $BENCH"
if [ $GREW = yes ] && [ $REACHED -ge $MIN ] && [ "$ALIVE" = yes ] && [ "$FS" = 0 ] && [ $BENCH != FAIL ]; then
  echo "[frontier] PASS"; exit 0
else
  echo "[frontier] FAIL (logs in $L)"; exit 1
fi
