#!/usr/bin/env bash
# Sim-only fix for the PX4 SITL height bias (2026-12-02, Grok Bot for SEV).
# During Gazebo start-up the sim stutters (time jumps), EKF2 integrates bad IMU data
# and the baro bias latches an offset, so local z reads +0.6..2.3 m on the ground.
# Once the sim has settled, restart EKF2 while the drone is disarmed and sitting on
# the ground so it re-initialises at true zero. Does nothing if armed or airborne.
# PX4 location, in priority order:
#   1. PX4_DIR (exported)
#   2. $WS_ROOT/PX4-Autopilot (exported WS_ROOT)
#   3. the PX4 tree this script is installed in ($WS_ROOT/PX4-Autopilot/launch/, by gazebo-sim/setup/2_user_setup.sh)
#   4. ~/PX4-Autopilot
_HERE=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
if [ -z "${PX4_DIR:-}" ] && [ -n "${WS_ROOT:-}" ]; then
  PX4_DIR="$WS_ROOT/PX4-Autopilot"
fi
if [ -z "${PX4_DIR:-}" ] && [ "$(basename "$_HERE")" = launch ] && [ "$(basename "$(dirname "$_HERE")")" = PX4-Autopilot ]; then
  PX4_DIR=$(cd "$_HERE/.." && pwd)
fi
B="${PX4_DIR:-$HOME/PX4-Autopilot}/build/px4_sitl_default/bin"
for i in $(seq 1 60); do $B/px4-listener vehicle_local_position >/dev/null 2>&1 && break; sleep 1; done
sleep "${REZERO_SETTLE:-15}"
lp=$($B/px4-listener vehicle_local_position)
z=$(awk '/ z:/{print $2; exit}' <<<"$lp"); db=$(awk '/dist_bottom:/{print $2; exit}' <<<"$lp")
armed=$($B/px4-listener vehicle_status | awk '/arming_state:/{print $2; exit}')
echo "[ekf_rezero] before: z=$z dist_bottom=$db arming_state=$armed"
if [ "$armed" = "1" ] && awk -v d="$db" 'BEGIN{exit !(d<0.3)}'; then
  $B/px4-ekf2 stop; sleep 1; $B/px4-ekf2 start; sleep 8
  echo "[ekf_rezero] after: z=$($B/px4-listener vehicle_local_position | awk '/ z:/{print $2; exit}')"
else
  echo "[ekf_rezero] skipped (armed or not on ground)"
fi
