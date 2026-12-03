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
