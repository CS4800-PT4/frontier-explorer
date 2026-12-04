# Resolve the frontier-explorer repo and the workspace root next to it.
# Source this file (do not execute it):
#   source "$(dirname "${BASH_SOURCE[0]}")/../ws_root.sh"     # from gazebo-sim/{setup,scripts,tests}
#
# Same rule as uav-explorer/jetson-runner/02_build.sh and 03_env.sh:
#   FRONTIER_REPO = this repository (the directory above gazebo-sim/)
#   WS_ROOT       = the directory that contains the repo, unless WS_ROOT is already exported
# Workspaces the sim setup builds or installs live under WS_ROOT:
#   $WS_ROOT/mavros_ws  $WS_ROOT/ros2_ws  $WS_ROOT/ego_ws  $WS_ROOT/px4_ego_ws
#   $WS_ROOT/PX4-Autopilot  $WS_ROOT/ego-planner-ros2-sim  $WS_ROOT/ros_proj
#   $WS_ROOT/ros_gz_ws  $WS_ROOT/Micro-XRCE-DDS-Agent  $WS_ROOT/.simulation-gazebo
# When the repo is ~/frontier-explorer, WS_ROOT is ~ and every path is what it was before.
_FE_WS_HELPER_DIR=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
FRONTIER_REPO="${FRONTIER_REPO:-$(cd "$_FE_WS_HELPER_DIR/.." && pwd)}"
export FRONTIER_REPO
export WS_ROOT="${WS_ROOT:-$(cd "$FRONTIER_REPO/.." && pwd)}"
unset _FE_WS_HELPER_DIR

# arm64 (Jetson): ros-humble-ros-gzharmonic is amd64-only, so setup/jetson_sim_setup.sh builds
# ros_gz_bridge for Harmonic from source into $WS_ROOT/ros_gz_ws. Sourcing it here puts it in
# every sim script and test. A workspace sourced before /opt/ros/humble stays ahead of it, so the
# scripts' own "source /opt/ros/humble/setup.bash" afterwards doesn't hide it.
# FE_SKIP_ROS_GZ=1 (set by the setup scripts) leaves it out, so the ego_ws / px4_ego_ws / repo
# builds that the hardware also uses don't get ros_gz_ws baked into their setup.bash.
if [ -z "${FE_SKIP_ROS_GZ:-}" ] && [ -f "$WS_ROOT/ros_gz_ws/install/setup.bash" ]; then
  export GZ_VERSION=harmonic
  # shellcheck disable=SC1091
  source "$WS_ROOT/ros_gz_ws/install/setup.bash"
fi

# Jetson: keep the sim off the drone's ROS domain, so a sim's arm/offboard commands and
# "ros2 param set /mavros/param ..." can never reach a real flight stack started later.
# (Open RViz / ros2 CLI for the sim with the same ROS_DOMAIN_ID.)
if [ "$(uname -m)" = aarch64 ]; then
  export ROS_DOMAIN_ID="${SIM_ROS_DOMAIN_ID:-42}"
fi

# Sim scripts call this before they start or stop anything. Their cleanup pkills MAVROS, the
# XRCE agent and EGO by name, which would also take down the drone's flight stack on the Jetson.
fe_sim_hw_guard() {
  [ "${SIM_ALLOW_WITH_HARDWARE:-0}" = 1 ] && return 0
  local hw
  # "|| true": finding nothing is the normal case, and must not trip set -e / pipefail in callers
  hw=$(pgrep -af "[M]icroXRCEAgent serial|[r]os2 launch .*hardware\.launch\.py" 2>/dev/null | grep -v "udp4" | head -1) || true
  if [ -n "$hw" ]; then
    echo "!!! The drone's hardware stack is running: $hw"
    echo "    Stop it first (Ctrl+C in its terminal). The sim scripts would kill its MAVROS / XRCE agent / EGO."
    echo "    SIM_ALLOW_WITH_HARDWARE=1 skips this check."
    exit 1
  fi
}
