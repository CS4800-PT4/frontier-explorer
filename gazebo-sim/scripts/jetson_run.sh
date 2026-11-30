#!/usr/bin/env bash
# Run a Gazebo sim command on the Jetson with the sim's own home folder (see ../setup/jetson_env.sh).
#   bash gazebo-sim/scripts/jetson_run.sh gazebo-sim/tests/e2e_test.sh 4.0 2.0
#   bash gazebo-sim/scripts/jetson_run.sh gazebo-sim/scripts/frontier_demo.sh
#   bash gazebo-sim/scripts/jetson_run.sh            (a shell in the sim env; type exit to leave)
# Each run first copies the repo to SIM_REPO (~/jetson-sim/frontier-explorer) and runs from there.
# The sim scripts build uav_frontier_exploration into <repo>/install against the sim's px4_msgs;
# doing that in the real repo would mix it into the drone's build.
HERE=$(cd "$(dirname "$0")" && pwd)
REPO=$(cd "$HERE/../.." && pwd)
# shellcheck source=../setup/jetson_env.sh
source "$REPO/gazebo-sim/setup/jetson_env.sh"

[ -x "$SIM_HOME/PX4-Autopilot/build/px4_sitl_default/bin/px4" ] || {
  echo "!!! The sim isn't installed in $SIM_HOME yet. Run: bash gazebo-sim/setup/jetson_setup.sh"; exit 1; }
case ${1:-} in
  *launch_all.sh) echo "!!! Use gazebo-sim/scripts/frontier_demo.sh or demo.sh instead (launch_all is WSL only)"; exit 1 ;;
esac

# --- copy the repo (keeps the copy's build/install/log so rebuilds stay fast) ---
dest=$(realpath -m "$SIM_REPO")
[ "$dest" != "$REPO" ] || { echo "!!! SIM_REPO can't be the repo itself"; exit 1; }
if [ -d "$dest" ] && [ ! -f "$dest/.jetson-sim-copy" ] && [ -n "$(ls -A "$dest")" ]; then
  echo "!!! $dest already exists and isn't a sim copy. Set SIM_REPO to another folder."; exit 1
fi
mkdir -p "$dest"
rsync -a --delete --exclude=/.git --exclude=/build --exclude=/install --exclude=/log \
  --exclude=/.jetson-sim-copy "$REPO/" "$dest/" || { echo "!!! Copying the repo to $dest failed"; exit 1; }
touch "$dest/.jetson-sim-copy"

# A script path inside the real repo runs the copy's version instead
if [ $# -gt 0 ] && [ -f "$1" ]; then
  p=$(realpath "$1")
  case $p in "$REPO"/*) shift; set -- "$dest/${p#"$REPO"/}" "$@" ;; esac
fi
cd "$dest" || exit 1
if [ $# = 0 ]; then exec bash; fi
case $1 in
  *.sh) exec bash "$@" ;;
  *) exec "$@" ;;
esac
