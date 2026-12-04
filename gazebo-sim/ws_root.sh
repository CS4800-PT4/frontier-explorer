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
if [ -f "$WS_ROOT/ros_gz_ws/install/setup.bash" ]; then
  export GZ_VERSION=harmonic
  # shellcheck disable=SC1091
  source "$WS_ROOT/ros_gz_ws/install/setup.bash"
fi
