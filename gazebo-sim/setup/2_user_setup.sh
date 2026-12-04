#!/usr/bin/env bash
# Part 2 (no sudo): clone, apply our patches, copy sim files, build. Safe to re-run.
# Run after: sudo bash gazebo-sim/setup/1_sudo_install.sh
# Expects $WS_ROOT/PX4-Autopilot, $WS_ROOT/ros2_ws (px4_msgs matching PX4) and MicroXRCEAgent to already exist.
# WS_ROOT defaults to the parent of this repo; set it with: export WS_ROOT=/path/to/workspaces
set -eo pipefail

HERE=$(cd "$(dirname "$0")" && pwd)
PATCHES=$(cd "$HERE/../../uav-explorer/patches" && pwd)
# WS_ROOT = directory that contains this repo (same rule as jetson-runner/02_build.sh); export WS_ROOT to override
# FE_SKIP_ROS_GZ: don't bake the Jetson's ros_gz_ws into ego_ws / px4_ego_ws / the repo's install
# (the hardware build sources those too); the sim scripts source ros_gz_ws themselves at run time
export FE_SKIP_ROS_GZ=1
# shellcheck disable=SC1091
source "$HERE/../ws_root.sh"
echo "=== repo: $FRONTIER_REPO   WS_ROOT: $WS_ROOT ==="
source /opt/ros/humble/setup.bash

# Jetson (8 GB): apt MAVROS instead of the source build, and 2 build jobs, unless the caller
# (jetson_sim_setup.sh) already chose. Same idea as jetson-runner/02_build.sh. No change on a PC.
CW=""
EGO_PKGS=""
if [ "$(uname -m)" = aarch64 ]; then
  # The sim only launches ego_planner (ego_planner_node + traj_server), the same packages the
  # hardware build makes, so skip the 14 simulator/util packages (SIM_EGO_ALL=1 builds them all)
  [ "${SIM_EGO_ALL:-0}" = 1 ] || EGO_PKGS="--packages-up-to ego_planner quadrotor_msgs"
  if [ -z "${MAVROS_FROM_APT:-}" ] && dpkg -s ros-humble-mavros >/dev/null 2>&1 \
      && [ ! -d "$WS_ROOT"/mavros_ws/src/mavros ]; then
    MAVROS_FROM_APT=1
  fi
  export MAKEFLAGS=${MAKEFLAGS:--j2}
  [ -n "${COLCON_DEFAULTS_FILE:-}" ] || CW="--parallel-workers ${COLCON_WORKERS:-2}"
fi

clone() { local dir=${!#}; [ -d "$dir/.git" ] || git clone "$@"; }   # last arg = target dir

# Put a repo on branch 'sim-fixes' and apply any of our patches it doesn't have yet
# (matched by commit subject, so re-running after a pull picks up new patches)
apply_patches() {  # repo_dir patch_subdir
  local p subject
  cd "$1"
  if git rev-parse --verify -q sim-fixes >/dev/null; then git checkout -q sim-fixes
  else git checkout -q -b sim-fixes
  fi
  for p in "$PATCHES/$2"/*.patch; do
    subject=$(sed -n 's/^Subject: \[PATCH[^]]*\] //p' "$p")
    # no grep -q: it exits early, git log gets SIGPIPE, and pipefail treats that as "not found"
    git log --format=%s | grep -xF -- "$subject" >/dev/null && continue
    git -c user.name="${GIT_NAME:-sim-setup}" -c user.email="${GIT_EMAIL:-sim-setup@localhost}" am -q "$p"
  done
  cd - >/dev/null
}

# --- NumPy: PX4's setup pip-installs NumPy 2.x into ~/.local, which breaks
#     ROS Humble's cv_bridge/OpenCV (depth_gz_bridge.py crashes with _ARRAY_API not found)
pip3 install --user -q "numpy<2"

# --- MAVROS from source (ros-humble-mavros binary is missing from the ROS apt repo) ---
if [ "${MAVROS_FROM_APT:-0}" = 1 ] && [ ! -d "$WS_ROOT"/mavros_ws/install/mavros ]; then
  # Jetson (set by jetson_sim_setup.sh): the hardware setup already installed ros-humble-mavros
  # from apt, so skip the ~1 h source build. The sim scripts still source this file.
  mkdir -p "$WS_ROOT"/mavros_ws/install
  echo "# MAVROS comes from apt (/opt/ros/humble); see gazebo-sim/setup/jetson_sim_setup.sh" \
    > "$WS_ROOT"/mavros_ws/install/setup.bash
else
  mkdir -p "$WS_ROOT"/mavros_ws/src
  clone --depth 1 --branch 2.15.1 https://github.com/mavlink/mavros.git "$WS_ROOT"/mavros_ws/src/mavros
  # mavros_msgs comes from apt (2.15.1); skip tests/examples
  touch "$WS_ROOT"/mavros_ws/src/mavros/{mavros_msgs,test_mavros,mavros_examples}/COLCON_IGNORE
  ( cd "$WS_ROOT"/mavros_ws && MAKEFLAGS=${MAKEFLAGS:--j6} colcon build $CW --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF )
fi

# --- Sim repo (patched: ego world default, optional headless Gazebo, world/spawn selection) ---
clone https://github.com/DongnanHu6556/ego-planner-ros2-sim.git "$WS_ROOT"/ego-planner-ros2-sim
apply_patches "$WS_ROOT"/ego-planner-ros2-sim ego-planner-ros2-sim
mkdir -p "$WS_ROOT"/PX4-Autopilot/launch "$WS_ROOT"/ros_proj/gazebo_start
cp "$WS_ROOT"/ego-planner-ros2-sim/px4_sitl_ros2.launch.py "$WS_ROOT"/PX4-Autopilot/launch/
# EKF2 ground re-zero (sim height-bias fix); px4_sitl_ros2.launch.py runs it via a TimerAction
install -m 755 "$HERE/../scripts/ekf_ground_rezero.sh" "$WS_ROOT"/PX4-Autopilot/launch/ekf_ground_rezero.sh
cp "$WS_ROOT"/ego-planner-ros2-sim/simulation-gazebo "$WS_ROOT"/ego-planner-ros2-sim/depth_gz_bridge.py "$WS_ROOT"/ros_proj/gazebo_start/
chmod +x "$WS_ROOT"/ros_proj/gazebo_start/simulation-gazebo "$WS_ROOT"/ros_proj/gazebo_start/depth_gz_bridge.py

# Download gazebo models/worlds without launching the GUI, then add ego world
( cd "$WS_ROOT"/ros_proj/gazebo_start && python3 simulation-gazebo --world default --dryrun --model_store "$WS_ROOT"/.simulation-gazebo )
mkdir -p "$WS_ROOT"/.simulation-gazebo/worlds
cp "$WS_ROOT"/ego-planner-ros2-sim/ego.sdf "$WS_ROOT"/.simulation-gazebo/worlds/
bash "$HERE/warehouse_setup.sh"   # warehouse world + its models

# --- PX4 SITL binary (needed by the launch file) ---
if [ ! -x "$WS_ROOT"/PX4-Autopilot/build/px4_sitl_default/bin/px4 ]; then
  ( cd "$WS_ROOT"/PX4-Autopilot && make px4_sitl_default )
fi

# --- EGO planner (patched: 40 m map, ROS 2 goal-callback crash fix, ignore stale px4_msgs,
#     map safety settings from the environment) ---
source "$WS_ROOT"/ros2_ws/install/setup.bash
mkdir -p "$WS_ROOT"/ego_ws/src
clone https://github.com/DongnanHu6556/ego-swarm-ros2.git "$WS_ROOT"/ego_ws/src/ego-swarm-ros2
apply_patches "$WS_ROOT"/ego_ws/src/ego-swarm-ros2 ego-swarm-ros2
( cd "$WS_ROOT"/ego_ws && colcon build $CW $EGO_PKGS --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release )

# --- Offboard bridge (patched: vehicle_status_v4, PX4 1.15 local position topic) ---
mkdir -p "$WS_ROOT"/px4_ego_ws/src
clone https://github.com/DongnanHu6556/px4_ego.git "$WS_ROOT"/px4_ego_ws/src/px4_ego
apply_patches "$WS_ROOT"/px4_ego_ws/src/px4_ego px4_ego
source "$WS_ROOT"/ego_ws/install/setup.bash
( cd "$WS_ROOT"/px4_ego_ws && colcon build $CW --symlink-install )

# --- Explorers (this repo), both installed into $REPO/install ---
#   uav_frontier_exploration: hardware exploration_manager (also used by the go_best frontier demo/tests)
#   sim_frontier_exploration: sim_exploration_manager (warehouse sim explorer, gazebo-sim side)
( cd "$HERE/../.." && colcon build $CW --base-paths uav-explorer/uav_frontier_exploration gazebo-sim/sim_frontier_exploration --symlink-install --packages-select uav_frontier_exploration sim_frontier_exploration )

echo "=== Part 2 done. Verify with: bash "$HERE/../tests/e2e_test.sh" 4.0 2.0 ==="
