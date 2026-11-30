#!/usr/bin/env bash
# Install the Gazebo sim on the Jetson Orin Nano (JetPack 6, Ubuntu 22.04, ARM64).
# Does the README prerequisites (PX4 SITL, px4_msgs, XRCE agent) automatically, then runs
# 1_sudo_install.sh and 2_user_setup.sh, all inside SIM_HOME (default ~/jetson-sim, see jetson_env.sh).
# Run as your normal user (it asks for sudo when needed). Safe to re-run. Takes 1.5 to 2 h.
#   Usage: bash gazebo-sim/setup/jetson_setup.sh 2>&1 | tee ~/jetson_sim_setup.log
#   ALLOW_NON_JETSON=1   run it on a normal Ubuntu 22.04 machine anyway (for testing)
#   MAVROS_FROM_APT=0    build MAVROS from source like WSL does, even if the apt one is installed
set -eo pipefail

HERE=$(cd "$(dirname "$0")" && pwd)
PX4_COMMIT=860aca9864      # the PX4 commit the WSL sim was tested on
PX4_MSGS_COMMIT=d49263b    # px4_msgs matching that PX4

. /etc/os-release
[ "$VERSION_ID" = 22.04 ] || { echo "!!! Needs Ubuntu 22.04 (JetPack 6); this is $PRETTY_NAME"; exit 1; }
if [ ! -f /etc/nv_tegra_release ] && [ "${ALLOW_NON_JETSON:-0}" != 1 ]; then
  echo "!!! Not a Jetson. Set ALLOW_NON_JETSON=1 to run it anyway."; exit 1
fi
[ "$(id -u)" != 0 ] || { echo "!!! Run as your normal user, not with sudo."; exit 1; }
[ -f /opt/ros/humble/setup.bash ] || {
  echo "!!! No ROS 2 Humble. Run sudo bash uav-explorer/jetson-runner/01_sudo_install.sh first."; exit 1; }

# shellcheck source=jetson_env.sh
source "$HERE/jetson_env.sh"
mkdir -p "$SIM_HOME"
echo "=== Jetson sim: arch $(uname -m), sim home $SIM_HOME"

# colcon reads ~/.colcon/defaults.yaml: build 2 packages at a time instead of all cores
mkdir -p "$SIM_HOME/.colcon"
printf 'build:\n  parallel-workers: 2\n' > "$SIM_HOME/.colcon/defaults.yaml"
# git config (name, proxy, etc.) for the clones
if [ -f "$REAL_HOME/.gitconfig" ]; then cp -n "$REAL_HOME/.gitconfig" "$SIM_HOME/.gitconfig"; fi
# A shell that opens in the sim env (used by jetson_run.sh with no arguments)
cat > "$SIM_HOME/.bashrc" <<'RC'
source /opt/ros/humble/setup.bash
PS1="(jetson-sim) $PS1"
RC

# --- Gazebo Harmonic + ros_gz (in WSL these came from PX4's ubuntu.sh; here we add the repo ourselves) ---
echo "=== Gazebo Harmonic"
if ! dpkg -s gz-harmonic >/dev/null 2>&1 || ! dpkg -s ros-humble-ros-gzharmonic >/dev/null 2>&1; then
  sudo apt-get update
  sudo apt-get install -y curl lsb-release gnupg rsync
  sudo curl -sSL https://packages.osrfoundation.org/gazebo.gpg -o /usr/share/keyrings/pkgs-osrf-archive-keyring.gpg
  echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/pkgs-osrf-archive-keyring.gpg] http://packages.osrfoundation.org/gazebo/ubuntu-stable $(lsb_release -cs) main" \
    | sudo tee /etc/apt/sources.list.d/gazebo-stable.list >/dev/null
  sudo apt-get update
  sudo apt-get install -y gz-harmonic ros-humble-rviz2
  sudo apt-get install -y ros-humble-ros-gzharmonic || {
    echo "!!! ros-humble-ros-gzharmonic is not available for $(dpkg --print-architecture)."
    echo "    Send this log to Aaron; the sim's depth bridge needs it."; exit 1; }
fi
command -v rsync >/dev/null || sudo apt-get install -y rsync

# --- PX4 SITL ---
echo "=== PX4 $PX4_COMMIT"
if [ ! -d "$HOME/PX4-Autopilot/.git" ]; then
  git clone --recursive https://github.com/PX4/PX4-Autopilot.git "$HOME/PX4-Autopilot"
fi
( cd "$HOME/PX4-Autopilot" && git checkout -q "$PX4_COMMIT" && git submodule update --init --recursive )
if [ ! -f "$SIM_HOME/.px4_deps_done" ]; then
  # --no-nuttx: no flight-controller cross compiler (not needed for SITL)
  # --no-sim-tools: Gazebo is installed above
  bash "$HOME/PX4-Autopilot/Tools/setup/ubuntu.sh" --no-nuttx --no-sim-tools
  touch "$SIM_HOME/.px4_deps_done"
fi
if [ ! -x "$HOME/PX4-Autopilot/build/px4_sitl_default/bin/px4" ]; then
  # j=2 / CMAKE_BUILD_PARALLEL_LEVEL keep PX4's ninja build to 2 jobs
  ( cd "$HOME/PX4-Autopilot" && CMAKE_BUILD_PARALLEL_LEVEL=2 make px4_sitl_default j=2 )
fi

# --- px4_msgs matching that PX4, in the sim's own ~/ros2_ws (the drone's uses release/1.15) ---
echo "=== px4_msgs $PX4_MSGS_COMMIT"
source /opt/ros/humble/setup.bash
mkdir -p "$HOME/ros2_ws/src"
[ -d "$HOME/ros2_ws/src/px4_msgs/.git" ] || git clone https://github.com/PX4/px4_msgs.git "$HOME/ros2_ws/src/px4_msgs"
( cd "$HOME/ros2_ws/src/px4_msgs" && git checkout -q "$PX4_MSGS_COMMIT" )
[ -f "$HOME/ros2_ws/install/setup.bash" ] || ( cd "$HOME/ros2_ws" && colcon build )

# --- Micro XRCE-DDS agent. jetson-runner/02_build.sh already installs v2.4.2 system-wide. ---
echo "=== Micro XRCE-DDS agent"
if ! command -v MicroXRCEAgent >/dev/null; then
  [ -d "$HOME/Micro-XRCE-DDS-Agent/.git" ] || \
    git clone --branch v2.4.2 https://github.com/eProsima/Micro-XRCE-DDS-Agent.git "$HOME/Micro-XRCE-DDS-Agent"
  # the 2.12.x Fast-DDS branch it downloads was deleted upstream; use its last tag
  sed -i 's/set(_fastdds_tag 2\.12\.x)/set(_fastdds_tag v2.12.2)/' "$HOME/Micro-XRCE-DDS-Agent/CMakeLists.txt"
  ( cd "$HOME/Micro-XRCE-DDS-Agent" && mkdir -p build && cd build && cmake .. && make && sudo make install && sudo ldconfig /usr/local/lib/ )
fi

# --- MAVROS: the drone setup (01_sudo_install.sh) already installs ros-humble-mavros from apt.
#     Use it instead of the ~1 h source build WSL needs. ---
if [ -z "${MAVROS_FROM_APT:-}" ]; then
  if dpkg -s ros-humble-mavros >/dev/null 2>&1; then MAVROS_FROM_APT=1; else MAVROS_FROM_APT=0; fi
fi
export MAVROS_FROM_APT

# --- The normal sim setup ---
echo "=== gazebo-sim/setup/1_sudo_install.sh"
sudo bash "$HERE/1_sudo_install.sh"
echo "=== gazebo-sim/setup/2_user_setup.sh"
bash "$HERE/2_user_setup.sh"

cat <<EOF
=== Jetson sim setup done ===
Every sim command goes through jetson_run.sh, so it uses the sim's own workspaces:
  bash gazebo-sim/scripts/jetson_run.sh gazebo-sim/tests/e2e_test.sh 4.0 2.0     # headless check, ~3 min
  bash gazebo-sim/scripts/jetson_run.sh gazebo-sim/scripts/frontier_demo.sh      # Gazebo + RViz on the monitor
  bash gazebo-sim/scripts/jetson_run.sh                                          # a shell in the sim env
EOF
