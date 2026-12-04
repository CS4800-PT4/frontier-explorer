#!/usr/bin/env bash
# One-command Gazebo sim setup for the Jetson Orin Nano (JetPack 6, Ubuntu 22.04, arm64).
# Does docs/FIXES_2026-12-02.md section 6B steps 2 to 4, plus what arm64 needs:
#   - Gazebo Harmonic from packages.osrfoundation.org, then 1_sudo_install.sh
#   - ros_gz_bridge for Harmonic built from source into $WS_ROOT/ros_gz_ws
#     (ros-humble-ros-gzharmonic is amd64-only; ../ws_root.sh sources the build for every sim script)
#   - px4_msgs (release/1.15) and the XRCE agent, only if the hardware build hasn't made them
#   - PX4 v1.15.4 SITL in $WS_ROOT/PX4-Autopilot
#   - MAVROS from apt (the hardware setup installs it) instead of the ~1 h source build
#   - then 2_user_setup.sh, which on the Jetson only builds the EGO packages the sim launches
#     (the hardware build already has them)
# Uses the same WS_ROOT as the hardware build (the repo's parent), so it reuses ros2_ws, ego_ws,
# px4_ego_ws and the XRCE agent from jetson-runner/02_build.sh. Safe to re-run: done steps are skipped.
#
# Order is set to save time: it asks for the sudo password once, does every download and apt
# install first, then runs the long builds unattended. Each step prints how long it took.
#
#   bash gazebo-sim/setup/jetson_sim_setup.sh 2>&1 | tee ~/jetson_sim_setup.log
#
# Options (environment variables):
#   JOBS=1                 ros_gz / EGO build jobs (default 2); 1 if a build gets "Killed" (out of memory)
#   PX4_JOBS=2             PX4 build jobs (default 4; PX4's files are small)
#   ALLOW_NON_JETSON=1     run it on a normal Ubuntu 22.04 PC anyway (testing)
#   ROS_GZ_FROM_SOURCE=1   build ros_gz even when ros-humble-ros-gzharmonic is installed (testing)
#   SKIP_APT=1             skip every sudo/apt step (testing on a machine that has the packages)
set -eo pipefail

HERE=$(cd "$(dirname "$0")" && pwd)
PX4_TAG=${PX4_TAG:-v1.15.4}
PX4_MSGS_BRANCH=${PX4_MSGS_BRANCH:-release/1.15}
ROS_GZ_BRANCH=${ROS_GZ_BRANCH:-humble}
JOBS=${JOBS:-2}
PX4_JOBS=${PX4_JOBS:-4}
export MAKEFLAGS="-j$JOBS"

T0=$(date +%s); STEP_T=$T0; STEP=checks
step() {
  local now; now=$(date +%s)
  echo "    ($STEP: $(( (now - STEP_T) / 60 )) min $(( (now - STEP_T) % 60 )) s)"
  STEP=$*; STEP_T=$now
  echo; echo "=== [jetson-sim] $*"
}
die() { echo "!!! $*"; exit 1; }
apt_ok() { [ "${SKIP_APT:-0}" != 1 ]; }

# colcon reads COLCON_DEFAULTS_FILE: build $JOBS packages at a time instead of one per core
COLCON_DEFAULTS_FILE=$(mktemp --suffix=.yaml)
printf 'build:\n  parallel-workers: %s\n' "$JOBS" > "$COLCON_DEFAULTS_FILE"
export COLCON_DEFAULTS_FILE
# PX4's ubuntu.sh pip-installs into ~/.local; keep NumPy below 2 there, or the hardware stack's
# cv_bridge breaks until 2_user_setup.sh puts NumPy 1.x back
PIP_CONSTRAINT=$(mktemp --suffix=.txt)
echo 'numpy<2' > "$PIP_CONSTRAINT"
export PIP_CONSTRAINT
SUDO_KEEPALIVE=""
on_exit() {
  local rc=$?
  rm -f "$COLCON_DEFAULTS_FILE" "$PIP_CONSTRAINT"
  [ -n "$SUDO_KEEPALIVE" ] && kill "$SUDO_KEEPALIVE" 2>/dev/null
  if [ "$rc" != 0 ]; then
    echo
    echo "!!! jetson_sim_setup.sh stopped during: $STEP (exit $rc)"
    echo "    Fix it or send ~/jetson_sim_setup.log, then re-run; finished steps are skipped."
    echo "    A build that was 'Killed' ran out of memory: re-run with JOBS=1 (or PX4_JOBS=2)."
  fi
}
trap on_exit EXIT

# --- checks ---
. /etc/os-release
[ "$VERSION_ID" = 22.04 ] || die "Needs Ubuntu 22.04 (JetPack 6); this is $PRETTY_NAME"
if [ "$(uname -m)" != aarch64 ] && [ "${ALLOW_NON_JETSON:-0}" != 1 ]; then
  die "This is for the Jetson (aarch64); this machine is $(uname -m). On a PC use 1_sudo_install.sh and 2_user_setup.sh (gazebo-sim/README.md), or set ALLOW_NON_JETSON=1."
fi
[ "$(id -u)" != 0 ] || die "Run as your normal user, not with sudo (it asks for your password once)."
[ -f /opt/ros/humble/setup.bash ] || die "No ROS 2 Humble. Run the hardware setup first: bash uav-explorer/jetson-runner/00_bootstrap.sh"

# keep ros_gz_ws out of this environment, so 2_user_setup.sh doesn't bake it into the
# ego_ws / px4_ego_ws / repo builds the hardware shares (the final check turns it back on)
export FE_SKIP_ROS_GZ=1
# shellcheck disable=SC1091
source "$HERE/../ws_root.sh"
fe_sim_hw_guard   # don't rebuild ego_ws / px4_ego_ws under a running flight stack
# shellcheck disable=SC1091
source /opt/ros/humble/setup.bash
echo "=== [jetson-sim] arch $(uname -m), repo $FRONTIER_REPO, WS_ROOT $WS_ROOT, jobs: $JOBS (PX4 $PX4_JOBS)"

# Ask for the password once and keep sudo alive, so the run doesn't sit at a prompt for an hour
if apt_ok; then
  echo "=== [jetson-sim] sudo password (asked once; everything after it runs unattended)"
  sudo -v
  ( while sleep 50; do kill -0 "$$" 2>/dev/null || exit 0; sudo -n true 2>/dev/null || exit 0; done ) &
  SUDO_KEEPALIVE=$!
fi

RGZ=$WS_ROOT/ros_gz_ws
PX4=$WS_ROOT/PX4-Autopilot
NEED_RGZ=1
if [ "${ROS_GZ_FROM_SOURCE:-0}" != 1 ] && dpkg -s ros-humble-ros-gzharmonic >/dev/null 2>&1; then NEED_RGZ=0; fi
[ -f "$RGZ/install/ros_gz_bridge/share/ros_gz_bridge/package.xml" ] && NEED_RGZ=0

# =================== Part A: downloads and system packages (needs sudo) ===================
if apt_ok; then
  step "Gazebo Harmonic (packages.osrfoundation.org)"
  if ! dpkg -s gz-harmonic >/dev/null 2>&1; then
    sudo apt-get update
    sudo apt-get install -y curl gnupg lsb-release
    sudo curl -fsSL https://packages.osrfoundation.org/gazebo.gpg -o /usr/share/keyrings/pkgs-osrf-archive-keyring.gpg
    echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/pkgs-osrf-archive-keyring.gpg] http://packages.osrfoundation.org/gazebo/ubuntu-stable $(lsb_release -cs) main" \
      | sudo tee /etc/apt/sources.list.d/gazebo-stable.list >/dev/null
    sudo apt-get update
    sudo apt-get install -y gz-harmonic
  else
    echo "already installed"
  fi
  step "sim apt packages (1_sudo_install.sh)"
  sudo bash "$HERE/1_sudo_install.sh"
fi

step "ros_gz source + dependencies"
if [ "$NEED_RGZ" = 0 ]; then
  echo "not needed (apt ros-humble-ros-gzharmonic, or already built in $RGZ)"
else
  export GZ_VERSION=harmonic   # ros_gz picks its Gazebo version (and rosdep its deps) from this
  mkdir -p "$RGZ/src"
  [ -d "$RGZ/src/ros_gz/.git" ] || git clone --depth 1 --branch "$ROS_GZ_BRANCH" https://github.com/gazebosim/ros_gz.git "$RGZ/src/ros_gz"
  echo "ros_gz $ROS_GZ_BRANCH at $(git -C "$RGZ/src/ros_gz" rev-parse --short HEAD)"
  if apt_ok; then
    [ -f /etc/ros/rosdep/sources.list.d/20-default.list ] || sudo rosdep init
    rosdep update --rosdistro humble
    # only the bridge and its message package. A key with no arm64 package shouldn't stop the
    # setup; the build later shows if something it needs is really missing.
    rosdep install -r -y -i --rosdistro humble \
      --from-paths "$RGZ/src/ros_gz/ros_gz_bridge" "$RGZ/src/ros_gz/ros_gz_interfaces" \
      || echo "!!! rosdep couldn't install every ros_gz dependency; trying the build anyway"
  fi
fi

step "PX4 $PX4_TAG source + dependencies"
if [ -d "$PX4" ] && [ ! -d "$PX4/.git" ]; then
  # an earlier 2_user_setup.sh run made PX4-Autopilot/launch before PX4 was cloned; move it aside
  echo "moving the non-git $PX4 to $PX4.before-clone.$$ (2_user_setup.sh puts launch/ back)"
  mv "$PX4" "$PX4.before-clone.$$"
fi
# Shallow and without --recursive: the full recursive clone is ~1.1 GB of submodules (NuttX,
# old simulators). PX4's build fetches the few submodules SITL needs by itself.
[ -d "$PX4/.git" ] || git clone --depth 1 --branch "$PX4_TAG" https://github.com/PX4/PX4-Autopilot.git "$PX4"
PX4_VER=$(git -C "$PX4" describe --tags --always 2>/dev/null || echo unknown)
echo "PX4 at $PX4_VER"
case $PX4_VER in
  v1.15*) ;;
  *) echo "!!! $PX4 is at $PX4_VER, not $PX4_TAG. The sim expects PX4 1.15 to match px4_msgs $PX4_MSGS_BRANCH."
     echo "    Continuing; to switch: git -C $PX4 checkout $PX4_TAG && git -C $PX4 submodule update --init --recursive" ;;
esac
# an interrupted clone leaves a repo without the build system; say so instead of a confusing make error
[ -f "$PX4/Makefile" ] || die "$PX4 looks like an interrupted clone (no Makefile). Move it aside and re-run."
if apt_ok && [ ! -f "$WS_ROOT/.jetson_sim_px4_deps_done" ]; then
  # --no-nuttx: no flight-controller cross compiler. --no-sim-tools: Gazebo is installed above.
  if bash "$PX4/Tools/setup/ubuntu.sh" --no-nuttx --no-sim-tools; then
    touch "$WS_ROOT/.jetson_sim_px4_deps_done"
  else
    echo "!!! PX4's ubuntu.sh reported an error; continuing. The PX4 build shows if it needs something."
  fi
fi

step "Micro XRCE-DDS agent"
if command -v MicroXRCEAgent >/dev/null; then
  echo "already installed: $(command -v MicroXRCEAgent)"
elif apt_ok; then
  [ -d "$WS_ROOT/Micro-XRCE-DDS-Agent/.git" ] || \
    git clone --branch v2.4.2 https://github.com/eProsima/Micro-XRCE-DDS-Agent.git "$WS_ROOT/Micro-XRCE-DDS-Agent"
  # the 2.12.x Fast-DDS branch it downloads was deleted upstream; use its last tag
  sed -i 's/set(_fastdds_tag 2\.12\.x)/set(_fastdds_tag v2.12.2)/' "$WS_ROOT/Micro-XRCE-DDS-Agent/CMakeLists.txt"
  ( cd "$WS_ROOT/Micro-XRCE-DDS-Agent" && mkdir -p build && cd build && cmake .. && make && sudo make install && sudo ldconfig /usr/local/lib/ )
else
  die "MicroXRCEAgent is missing and SKIP_APT=1 (installing it needs sudo)"
fi

# =================== Part B: builds (no prompts from here on) ===================
step "build ros_gz_bridge ($JOBS jobs)"
if [ "$NEED_RGZ" = 0 ]; then
  echo "not needed"
else
  ( cd "$RGZ" && colcon build --packages-up-to ros_gz_bridge \
      --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF )
fi

step "px4_msgs ($PX4_MSGS_BRANCH)"
if [ -f "$WS_ROOT/ros2_ws/install/px4_msgs/share/px4_msgs/package.xml" ]; then
  echo "already built in $WS_ROOT/ros2_ws ($(git -C "$WS_ROOT/ros2_ws/src/px4_msgs" rev-parse --abbrev-ref HEAD 2>/dev/null || echo '?'))"
else
  mkdir -p "$WS_ROOT/ros2_ws/src"
  [ -d "$WS_ROOT/ros2_ws/src/px4_msgs/.git" ] || \
    git clone --branch "$PX4_MSGS_BRANCH" https://github.com/PX4/px4_msgs.git "$WS_ROOT/ros2_ws/src/px4_msgs"
  ( cd "$WS_ROOT/ros2_ws" && colcon build --cmake-args -DCMAKE_BUILD_TYPE=Release )
fi

step "build PX4 SITL ($PX4_JOBS jobs)"
px4_build() { ( cd "$PX4" && CMAKE_BUILD_PARALLEL_LEVEL=$PX4_JOBS make px4_sitl_default j="$PX4_JOBS" ); }
if [ -x "$PX4/build/px4_sitl_default/bin/px4" ]; then
  echo "already built"
elif ! px4_build; then
  # in case some submodule isn't fetched on demand by the build: get them all once, then retry
  echo "!!! PX4 build failed; fetching all submodules and retrying once"
  git -C "$PX4" submodule update --init --recursive --depth 1 --jobs 4
  px4_build
fi

step "MAVROS"
if dpkg -s ros-humble-mavros >/dev/null 2>&1; then
  export MAVROS_FROM_APT=1
  echo "using apt ros-humble-mavros (no source build)"
else
  export MAVROS_FROM_APT=0
  echo "ros-humble-mavros not installed from apt; 2_user_setup.sh builds MAVROS 2.15.1 from source"
fi

# --- the normal sim setup: patches EGO / px4_ego / sim repo, worlds, explorers ---
step "2_user_setup.sh"
bash "$HERE/2_user_setup.sh"

# --- check that everything the sim tests need is findable ---
step "final check"
set +e
unset FE_SKIP_ROS_GZ
# shellcheck disable=SC1091
source "$HERE/../ws_root.sh"     # picks up ros_gz_ws now that it exists
for ws in mavros_ws ros2_ws ego_ws px4_ego_ws; do
  # shellcheck disable=SC1090
  [ -f "$WS_ROOT/$ws/install/setup.bash" ] && source "$WS_ROOT/$ws/install/setup.bash"
done
# shellcheck disable=SC1091
[ -f "$FRONTIER_REPO/install/setup.bash" ] && source "$FRONTIER_REPO/install/setup.bash"
fail=0
for p in ros_gz_bridge mavros px4_msgs ego_planner px4_ego_py uav_frontier_exploration sim_frontier_exploration; do
  if prefix=$(ros2 pkg prefix "$p" 2>/dev/null); then echo "ok      $p ($prefix)"
  else echo "MISSING $p"; fail=1; fi
done
if [ -x "$PX4/build/px4_sitl_default/bin/px4" ]; then echo "ok      PX4 SITL binary"; else echo "MISSING PX4 SITL binary"; fail=1; fi
if command -v gz >/dev/null; then echo "ok      gz ($(gz sim --versions 2>/dev/null | head -1))"; else echo "MISSING gz"; fail=1; fi
STEP="final check"
[ "$fail" = 0 ] || exit 1
set -e
echo "=== [jetson-sim] total: $(( ($(date +%s) - T0) / 60 )) min"

cat <<EOF

=== Jetson sim setup done ===
Run these from a terminal on the Jetson's own desktop (over SSH, export DISPLAY=:0 first;
the depth camera needs the display to render). Logs go to ~/.ego_sim/.
  bash gazebo-sim/tests/smoke.sh                    # 100 s: PX4, Gazebo and MAVROS topics come up
  bash gazebo-sim/tests/e2e_test.sh 4.0 2.0         # headless single-goal EGO flight
  bash gazebo-sim/tests/hw_profile_test.sh 3        # the real hardware.launch.py + explorer in the sim
  bash gazebo-sim/scripts/frontier_demo.sh          # Gazebo + RViz demo; stop with scripts/demo_stop.sh
EOF
