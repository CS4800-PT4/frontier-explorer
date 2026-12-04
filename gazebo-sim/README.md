# Gazebo Simulation

Scripts, launch files, worlds, and automated tests for running PX4 SITL + Gazebo Harmonic + EGO-Planner + `uav_frontier_exploration` on Ubuntu 22.04 (ROS 2 Humble) without physical drone hardware.

The full fix explanations and the Jetson hardware path are in [`docs/FIXES_2026-12-02.md`](../docs/FIXES_2026-12-02.md) (section 6 has the same run guide).

## Where things live: `REPO` and `WS_ROOT`

The repo can be anywhere. Everything the sim setup builds or installs goes in **`WS_ROOT`, the directory that contains the repo**, the same place and the same rule as the hardware build (`uav-explorer/jetson-runner/02_build.sh`). On the Jetson that is the directory with the hardware workspaces.

Set these once in **every** terminal:

```bash
export REPO=/path/to/frontier-explorer           # wherever you cloned it
export WS_ROOT="${WS_ROOT:-$(dirname "$REPO")}"   # to override, export WS_ROOT before this line
echo "REPO=$REPO  WS_ROOT=$WS_ROOT"
```

When the repo is `~/frontier-explorer`, `WS_ROOT` is `~`, so every path is the same as before.

| What | Path |
|------|------|
| this repo; Explorer install `$REPO/install` | `$REPO` |
| `mavros_ws`, `ros2_ws` (px4_msgs), `ego_ws` (EGO), `px4_ego_ws` (offboard bridge, mode keys) | `$WS_ROOT/<name>` |
| `PX4-Autopilot` (SITL; patched launch file and `ekf_ground_rezero.sh` in `launch/`) | `$WS_ROOT/PX4-Autopilot` |
| `ego-planner-ros2-sim`, `ros_proj/gazebo_start` (simulation-gazebo, depth/lidar bridges) | `$WS_ROOT/<name>` |
| `ros_gz_ws` (arm64 only), `Micro-XRCE-DDS-Agent` | `$WS_ROOT/<name>` |
| Gazebo models/worlds store | `$WS_ROOT/.simulation-gazebo` |

The sim scripts find `WS_ROOT` themselves through `gazebo-sim/ws_root.sh`. The installed PX4 launch file and `ekf_ground_rezero.sh` look, in order, at `PX4_DIR`, `WS_ROOT`, their own installed location, and finally `~/PX4-Autopilot`.

## 1. Prerequisites

- Ubuntu 22.04 with ROS 2 Humble.
- `$WS_ROOT/PX4-Autopilot` (v1.15), `$WS_ROOT/ros2_ws` with `px4_msgs` (`release/1.15`), and `MicroXRCEAgent`. On a Jetson that already ran the hardware build (`00_bootstrap.sh` / `02_build.sh`), these exist. Otherwise see one-time setup, step 3.
- Clone the branch:

  ```bash
  cd "$(dirname "$REPO")"
  [ -d "$REPO" ] || git clone https://github.com/CS4800-PT4/frontier-explorer.git "$REPO"
  cd "$REPO"
  git fetch && git checkout consolidate-uav-explorer && git pull origin consolidate-uav-explorer
  ```

## 2. One-time setup

### On the Jetson: one command

On the Jetson (arm64), `setup/jetson_sim_setup.sh` does steps 2 to 4 below plus the arm64 extras. It
builds `ros_gz_bridge` for Harmonic from source into `$WS_ROOT/ros_gz_ws`, since
`ros-humble-ros-gzharmonic` is amd64-only. `ws_root.sh` then sources that workspace, so the sim
scripts and tests find it without extra steps.

To keep it short, the setup reuses what the hardware build already made: `ros2_ws`, the XRCE agent,
apt MAVROS, and the EGO packages (on the Jetson the sim only builds the `ego_planner` packages it
launches). It also clones PX4 shallow and lets PX4's build fetch only the submodules SITL needs.
It asks for the sudo password once at the start, does all downloads and apt installs first, then
runs the builds unattended. Every step prints how long it took. Builds use 2 jobs (`JOBS`) so the
8 GB board doesn't run out of memory, except PX4, which uses 4 (`PX4_JOBS`).

Run the hardware setup (`00_bootstrap.sh`) first. The setup is safe to re-run and skips steps that
are already done.

```bash
bash "$REPO"/gazebo-sim/setup/jetson_sim_setup.sh 2>&1 | tee ~/jetson_sim_setup.log
# then, from a terminal on the Jetson's desktop (over SSH: export DISPLAY=:0 first)
bash "$REPO"/gazebo-sim/tests/smoke.sh
bash "$REPO"/gazebo-sim/tests/e2e_test.sh 4.0 2.0
bash "$REPO"/gazebo-sim/tests/frontier_test.sh 3
```

If a build gets "Killed" (out of memory), re-run with `JOBS=1`. After a `git pull`, re-run the same
command; finished steps are skipped. On a PC, use the steps below instead.

Two Jetson-only safety rules, both set in `ws_root.sh`:

- The sim runs on its own ROS domain (`ROS_DOMAIN_ID=42`, change with `SIM_ROS_DOMAIN_ID`), so sim
  commands can't reach a real flight stack. To watch a sim from another terminal, run
  `export ROS_DOMAIN_ID=42` there first.
- The sim scripts and tests refuse to run while the drone's stack (`04_run_stack.sh`) is up,
  because their cleanup kills MAVROS, the XRCE agent and EGO by name. Stop the hardware stack first.

**Step 1 — ROS 2 Humble + MAVROS** (skip if already installed, e.g. by the Jetson `00_bootstrap.sh`):

```bash
sudo bash "$REPO"/uav-explorer/jetson-runner/01_sudo_install.sh
```

**Step 2 — Gazebo Harmonic + sim packages:**

```bash
sudo curl -fsSL https://packages.osrfoundation.org/gazebo.gpg -o /usr/share/keyrings/pkgs-osrf-archive-keyring.gpg
echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/pkgs-osrf-archive-keyring.gpg] http://packages.osrfoundation.org/gazebo/ubuntu-stable $(lsb_release -cs) main" | sudo tee /etc/apt/sources.list.d/gazebo-stable.list
if [ "$(uname -m)" = aarch64 ]; then
  sed 's/ros-humble-ros-gzharmonic/gz-harmonic/' "$REPO"/gazebo-sim/setup/1_sudo_install.sh | sudo bash
else
  sudo bash "$REPO"/gazebo-sim/setup/1_sudo_install.sh
fi
```

**Step 2b — arm64 (Jetson) only: build `ros_gz` for Harmonic from source.** `ros-humble-ros-gzharmonic` and its sub-packages are amd64-only, and the arm64 `ros-humble-ros-gz*` packages pair with Gazebo Fortress. This step is untested on a Jetson.

```bash
source /opt/ros/humble/setup.bash
export GZ_VERSION=harmonic
mkdir -p "$WS_ROOT"/ros_gz_ws/src
[ -d "$WS_ROOT"/ros_gz_ws/src/ros_gz ] || git clone -b humble https://github.com/gazebosim/ros_gz.git "$WS_ROOT"/ros_gz_ws/src/ros_gz
cd "$WS_ROOT"/ros_gz_ws
rosdep install -r --from-paths src -i -y --rosdistro humble
colcon build --parallel-workers 2 --cmake-args -DCMAKE_BUILD_TYPE=Release
```

On arm64, also `source "$WS_ROOT"/ros_gz_ws/install/setup.bash` right after `/opt/ros/humble/setup.bash` in every terminal, including before step 4.

**Step 3 — px4_msgs, Micro XRCE-DDS Agent, PX4 v1.15** (skip what already exists):

```bash
source /opt/ros/humble/setup.bash
mkdir -p "$WS_ROOT"/ros2_ws/src
[ -d "$WS_ROOT"/ros2_ws/src/px4_msgs ] || git clone --branch release/1.15 https://github.com/PX4/px4_msgs.git "$WS_ROOT"/ros2_ws/src/px4_msgs
( cd "$WS_ROOT"/ros2_ws && colcon build --cmake-args -DCMAKE_BUILD_TYPE=Release )

if ! command -v MicroXRCEAgent >/dev/null; then
  git clone --branch v2.4.2 https://github.com/eProsima/Micro-XRCE-DDS-Agent.git "$WS_ROOT"/Micro-XRCE-DDS-Agent
  sed -i 's/set(_fastdds_tag 2\.12\.x)/set(_fastdds_tag v2.12.2)/' "$WS_ROOT"/Micro-XRCE-DDS-Agent/CMakeLists.txt
  ( cd "$WS_ROOT"/Micro-XRCE-DDS-Agent && mkdir -p build && cd build && cmake .. && make && sudo make install && sudo ldconfig /usr/local/lib/ )
fi

[ -d "$WS_ROOT"/PX4-Autopilot ] || git clone --recursive --branch v1.15.4 https://github.com/PX4/PX4-Autopilot.git "$WS_ROOT"/PX4-Autopilot
bash "$WS_ROOT"/PX4-Autopilot/Tools/setup/ubuntu.sh --no-nuttx
```

**Step 4 — Clone, patch, build the sim workspaces** (re-run after every pull; it only applies patches it hasn't applied yet):

```bash
bash "$REPO"/gazebo-sim/setup/2_user_setup.sh
```

It builds `$WS_ROOT/mavros_ws`, clones and patches `ego-planner-ros2-sim` (`0001`–`0004`), installs the patched PX4 launch file and `ekf_ground_rezero.sh` into `$WS_ROOT/PX4-Autopilot/launch/`, copies the sim scripts into `$WS_ROOT/ros_proj/gazebo_start`, stages the warehouse world in `$WS_ROOT/.simulation-gazebo`, builds `px4_sitl_default` if missing, applies `ego-swarm-ros2` `0001`–`0012` and builds `$WS_ROOT/ego_ws` (20 packages), applies the `px4_ego` patches and builds `$WS_ROOT/px4_ego_ws` (1 package, `px4_ego_py`), and builds the Explorer into `$REPO/install`.

Setup checks:

```bash
git -C "$WS_ROOT"/ego_ws/src/ego-swarm-ros2 log --format=%s -1    # Raise the default virtual ceiling to 2.5 m
git -C "$WS_ROOT"/ego-planner-ros2-sim log --format=%s -1         # Find PX4, Gazebo models and sim scripts under WS_ROOT
ls -l "$WS_ROOT"/PX4-Autopilot/launch/ekf_ground_rezero.sh        # -rwxr-xr-x
ls "$REPO"/install/uav_frontier_exploration/lib/uav_frontier_exploration/   # exploration_manager
ls "$REPO"/install/sim_frontier_exploration/lib/sim_frontier_exploration/   # sim_exploration_manager
```

## 3. Per-run: terminals A to F

Do the `REPO` / `WS_ROOT` block at the top in each terminal first. Start them in this order. On arm64, add `$WS_ROOT/ros_gz_ws` right after `/opt/ros/humble`.

### Terminal A — PX4 SITL + Gazebo (the EKF rezero runs by itself)

```bash
source /opt/ros/humble/setup.bash
source "$WS_ROOT"/mavros_ws/install/setup.bash
source "$WS_ROOT"/ros2_ws/install/setup.bash
GZ_WORLD=default_warehouse ros2 launch "$WS_ROOT"/PX4-Autopilot/launch/px4_sitl_ros2.launch.py
```

About 25–35 s after launch you should see `[ekf_rezero] before: z=...` and then `[ekf_rezero] after: z=...` close to 0. The world stays running for the whole session.

### Terminal B — EGO-Planner from `$WS_ROOT/ego_ws`

| Variable | Set to | If unset (this branch) |
|----------|--------|------------------------|
| `EGO_GROUND` | `0.3` | `0.3` (patch 0009) |
| `EGO_CEIL` | `2.5` | `2.5` (patch 0011) |
| `EGO_INFLATION` | `0.4` | `0.40` (patch 0007) |

```bash
source /opt/ros/humble/setup.bash
source "$WS_ROOT"/ros2_ws/install/setup.bash
source "$WS_ROOT"/ego_ws/install/setup.bash
export EGO_GROUND=0.3 EGO_CEIL=2.5 EGO_INFLATION=0.4
ros2 launch ego_planner single_uav_gazebo.launch.py
```

With the 2 m takeoff, `EGO_CEIL=2.5` leaves about 0.40 m of clearance under the solid ceiling band, which starts at z = 2.40 (see section 4 of the fixes doc).

### Terminal C — offboard bridge from `$WS_ROOT/px4_ego_ws`

Use `$WS_ROOT/px4_ego_ws`, not an old `~/px4_ego`.

```bash
source /opt/ros/humble/setup.bash
source "$WS_ROOT"/ros2_ws/install/setup.bash
source "$WS_ROOT"/ego_ws/install/setup.bash
source "$WS_ROOT"/px4_ego_ws/install/setup.bash
ros2 run px4_ego_py offboard_control_test
```

### Terminal D — mode keys

Press `t` to take off and arm, then `o` for offboard. `o` must come before the explorer.

```bash
source /opt/ros/humble/setup.bash
source "$WS_ROOT"/px4_ego_ws/install/setup.bash
cd "$WS_ROOT"/px4_ego_ws/src/px4_ego && python3 mode_key.py
```

### Terminal E — RViz + `world`→`odom` link (optional)

```bash
source /opt/ros/humble/setup.bash && source "$WS_ROOT"/ego_ws/install/setup.bash
ros2 run tf2_ros static_transform_publisher --frame-id world --child-frame-id odom &
ros2 launch ego_planner rviz.launch.py
```

### Terminal F — explorer (only after `o`)

```bash
source /opt/ros/humble/setup.bash
source "$WS_ROOT"/ros2_ws/install/setup.bash
source "$WS_ROOT"/ego_ws/install/setup.bash
source "$REPO"/install/setup.bash
ros2 run sim_frontier_exploration sim_exploration_manager
```

`sim_exploration_manager` is the warehouse sim explorer. Since 2026-12-03 it is its own package, `gazebo-sim/sim_frontier_exploration`, with the same code and parameter values as before. The hardware explorer is `uav_frontier_exploration exploration_manager` (the one behind `/frontier/go_best`); it now uses the same exploration logic, but by default it only sends goals when `/frontier/go_best` is called.

### Success checks

- Terminal A: `[ekf_rezero] after: z=` is within about ±0.15 m.
- Ground height from MAVROS, with the drone on the ground:

  ```bash
  source /opt/ros/humble/setup.bash && source "$WS_ROOT"/mavros_ws/install/setup.bash
  ros2 topic echo --once /mavros/local_position/odom    # pose.pose.position.z ≈ 0
  ```

- Terminal B log: `[grid_map] persistent obstacle layer ON (<N> voxels)`.
- Live EGO parameters:

  ```bash
  ros2 param get /drone_0_ego_planner_node grid_map/ground_height         # 0.3
  ros2 param get /drone_0_ego_planner_node grid_map/virtual_ceil_height   # 2.5
  ros2 param get /drone_0_ego_planner_node grid_map/obstacles_inflation   # 0.4
  ros2 param get /drone_0_ego_planner_node grid_map/persistent_obstacles  # True
  ```

- No repeating `drone is in obstacle` on the ground or right after takeoff, and no floor-level cells in the inflated map in RViz.

### Restart only EGO and the bridge

Do not run a bare `pkill -f ego_planner`: it also kills RViz.

```bash
pkill -f ego_planner_node
pkill -f traj_server
pkill -f offboard_control_test
```

Then repeat terminals B and C. `bash "$REPO"/gazebo-sim/scripts/restart_planner.sh` restarts only the planner, and `bash "$REPO"/gazebo-sim/scripts/kill_all.sh` stops everything.

## Directory layout

```text
gazebo-sim/
├── README.md
├── ws_root.sh                         # Sets FRONTIER_REPO and WS_ROOT (sourced by the sim scripts)
├── setup/                             # One-time install, workspace build, and world staging
│   ├── 1_sudo_install.sh
│   ├── 2_user_setup.sh
│   └── warehouse_setup.sh
├── scripts/                           # Interactive demos and runtime control helpers
│   ├── demo.sh
│   ├── demo_stop.sh
│   ├── ekf_ground_rezero.sh
│   ├── frontier_demo.sh
│   ├── frontier_go.sh
│   ├── kill_all.sh
│   ├── launch_all.sh
│   └── restart_planner.sh
├── tests/                             # Automated headless and smoke test runners
│   ├── smoke.sh
│   ├── e2e_test.sh
│   ├── warehouse_test.sh
│   ├── frontier_test.sh
│   └── hw_profile_test.sh
├── sim_frontier_exploration/          # ROS 2 package: sim_exploration_manager (warehouse sim explorer)
├── launch/                            # ROS 2 launch and helper Python nodes
│   ├── px4_sitl_ros2.launch.py
│   ├── fake_zed.py
│   └── offboard_control_test.py
└── worlds/                            # Gazebo SDF world definitions
    ├── default_warehouse.sdf
    └── ego.sdf
```

### `setup/`
- `1_sudo_install.sh` — Installs Gazebo Harmonic, `ros-humble-ros-gzharmonic` (just `gz-harmonic` on arm64, where that package doesn't exist), and simulation apt packages.
- `jetson_sim_setup.sh` — Jetson (arm64) one-command setup: Gazebo, `ros_gz_bridge` from source, PX4 SITL, then `1_sudo_install.sh` and `2_user_setup.sh` (see "On the Jetson" above).
- `2_user_setup.sh` — Clones and patches sim workspaces (`../uav-explorer/patches/`), builds EGO/MAVROS/`px4_ego` under `$WS_ROOT`, and runs `warehouse_setup.sh`.
- `warehouse_setup.sh` — Downloads warehouse Gazebo Fuel models, adds mesh collisions, and copies `worlds/default_warehouse.sdf` into `$WS_ROOT/.simulation-gazebo`.

### `scripts/`
- `frontier_demo.sh` — Launches GUI Gazebo + RViz in the warehouse with frontier exploration enabled (`FRONTIER=1`).
- `frontier_go.sh` — Calls `/frontier/go_best` and waits for arrival in a loop (`bash gazebo-sim/scripts/frontier_go.sh 5`).
- `demo.sh` — Base GUI Gazebo + RViz click-to-fly demo (`2D Goal Pose`), auto-takeoff, and offboard entry.
- `demo_stop.sh` — Cleanly stops the simulation and restores temporary PX4 parameters changed by `demo.sh`.
- `ekf_ground_rezero.sh` — Sim-only PX4 height-bias fix. `setup/2_user_setup.sh` installs it to `$WS_ROOT/PX4-Autopilot/launch/`; `px4_sitl_ros2.launch.py` runs it 10 s after launch. It settles 15 s, then restarts EKF2 only if disarmed and `dist_bottom < 0.3` m.
- `kill_all.sh` — Force-kills all Gazebo/PX4/ROS simulation processes if `demo_stop.sh` hangs.
- `restart_planner.sh` — Hot-restarts only EGO-Planner while Gazebo and PX4 stay running.
- `launch_all.sh` — Optional WSL/Windows Terminal tab launcher (WSL-only; not used on native Linux).

### `tests/`
- `frontier_test.sh` — Headless automated warehouse frontier exploration test (also the engine behind `hw_profile_test.sh`).
- `hw_profile_test.sh` — Dry-runs `../uav-explorer/hardware.launch.py` inside Gazebo using `launch/fake_zed.py` and `../uav-explorer/jetson-runner/bench_check.sh` (`SIM=1`).
- `smoke.sh` — 100-second check that PX4, Gazebo, and MAVROS topics come up.
- `e2e_test.sh` — Headless single-goal EGO-Planner flight test (`bash gazebo-sim/tests/e2e_test.sh [goal_x] [goal_y]`).
- `warehouse_test.sh` — Headless multi-waypoint warehouse obstacle-course test (EGO only).

### `launch/` and `worlds/`
- `launch/px4_sitl_ros2.launch.py` — Reference copy of the PX4 SITL + Gazebo launch file. The file that runs is the patched one installed in `$WS_ROOT/PX4-Autopilot/launch/`.
- `launch/fake_zed.py` — Republishes Gazebo depth and odometry on ZED topic names for `tests/hw_profile_test.sh`.
- `launch/offboard_control_test.py` — Patched PX4 offboard takeoff bridge reference node.
- `worlds/default_warehouse.sdf` — Warehouse Gazebo world.
- `worlds/ego.sdf` — Compact EGO obstacle test world.

## MAVROS & Micro XRCE-DDS connection settings

Simulation uses local UDP links instead of physical USB/UART devices. `fcu_url` configures the MAVROS link (PX4 state out) and `xrce_args` configures `MicroXRCEAgent` (offboard setpoints in and `/fmu/out/...` status out).

| Parameter | Gazebo sim default | Real drone default | Where to edit |
|---|---|---|---|
| `fcu_url` (MAVROS) | `udp://:14540@127.0.0.1:14555` | `/dev/ttyACM0:57600` (USB) | Sim: `gazebo-sim/launch/px4_sitl_ros2.launch.py` & `gazebo-sim/tests/frontier_test.sh`<br>Drone: `uav-explorer/hardware.launch.py` |
| `xrce_args` (XRCE agent) | `udp4 -p 8888` | `serial --dev /dev/ttyTHS1 -b 921600` (UART) | Sim: `gazebo-sim/launch/px4_sitl_ros2.launch.py` & `gazebo-sim/tests/frontier_test.sh`<br>Drone: `uav-explorer/hardware.launch.py` |
| `gcs_url` (optional QGC) | *(unused)* | `""` (disabled) | Drone: `uav-explorer/hardware.launch.py` |

During `tests/hw_profile_test.sh`, `tests/frontier_test.sh` passes the sim UDP values as CLI overrides into `../uav-explorer/hardware.launch.py`. On the physical Jetson, `uav-explorer/jetson-runner/04_run_stack.sh` forwards extra CLI arguments the same way (e.g., `fcu_url:=/dev/ttyUSB0:921600`).

## Useful environment overrides

- `GZ_WORLD=default_warehouse` (or `default` for the smaller EGO world)
- `GZ_HEADLESS=1` (run Gazebo without GUI)
- `EGO_INFLATION`, `EGO_GROUND`, `EGO_CEIL` (obstacle padding and vertical flight band; defaults `0.4`, `0.3`, `2.5`)
- `WS_ROOT` (workspace directory; default is the repo's parent), `PX4_DIR` (PX4 tree for the installed launch file and `ekf_ground_rezero.sh`)

## Quick runs

```bash
# GUI frontier exploration demo in the warehouse
bash "$REPO"/gazebo-sim/scripts/frontier_demo.sh
# In a second terminal, fly 5 autonomous frontier steps:
bash "$REPO"/gazebo-sim/scripts/frontier_go.sh 5
# Clean shutdown:
bash "$REPO"/gazebo-sim/scripts/demo_stop.sh

# Headless dry-run of hardware.launch.py in Gazebo:
bash "$REPO"/gazebo-sim/tests/hw_profile_test.sh 5
```

## Fixes applied on 2026-12-02 that made the sim work (plus the 2026-12-03 WS_ROOT change)

Details are in [`docs/FIXES_2026-12-02.md`](../docs/FIXES_2026-12-02.md). Patches are in `uav-explorer/patches/` and are applied by commit subject by `gazebo-sim/setup/2_user_setup.sh`.

**PX4 height bias (SITL only)**
- `gazebo-sim/scripts/ekf_ground_rezero.sh`: waits 15 s for Gazebo to settle, then restarts EKF2 only if the drone is disarmed and `dist_bottom < 0.3` m, which clears the bad baro offset from the Gazebo startup stutter.
- `ego-planner-ros2-sim` patch `0003`: a 10 s `TimerAction` in `px4_sitl_ros2.launch.py` runs that script; setup installs both into `$WS_ROOT/PX4-Autopilot/launch/`.

**`ego-planner-ros2-sim` → `$WS_ROOT/ego-planner-ros2-sim`**
- `0001` Default to the EGO world; optional headless Gazebo.
- `0002` Select the Gazebo world and spawn pose from the environment (`GZ_WORLD`).
- `0003` Re-zero EKF2 on the ground after Gazebo settles.
- `0004` (2026-12-03) Find PX4, Gazebo models and sim scripts under `WS_ROOT` instead of `$HOME`.

**`ego-swarm-ros2` → `$WS_ROOT/ego_ws` (20 packages)**
- `0001` Fix goal handling for PX4 SITL sim (40 m map, ROS 2 goal-callback crash fix, ignore stale bundled `px4_msgs`).
- `0002` Allow map safety settings from the environment: `EGO_INFLATION`, `EGO_GROUND`, `EGO_CEIL`, `EGO_DEPTH_TIMEOUT`.
- `0003` Resume planning after a short depth/odom stall.
- `0004` Skip unknown (NaN, −inf) depth pixels in the map.
- `0005` Persistent obstacle layer: whole-map obstacle memory that the rolling window never clears (param `grid_map/persistent_obstacles`).
- `0006` A* search pool 200×200×80 (was 100³).
- `0007` Default obstacle inflation 0.40 m (fallback was 0.19).
- `0008` Map 48 m in x for the warehouse (sim launch only).
- `0009` Default ground 0.3 m and ceiling 2.0 m.
- `0010` Solid virtual ceiling: blocks every cell from the ceiling layer to the top of the map.
- `0011` Raise the default virtual ceiling to 2.5 m for 2 m takeoff clearance.
- `0012` Use a neutral persistent-obstacle log: `[grid_map] persistent obstacle layer ON (<N> voxels)` (comment wording only; no behavior change).

**`px4_ego` → `$WS_ROOT/px4_ego_ws` (1 package, `px4_ego_py`)**
- `0001` Subscribe to `vehicle_status_v4` (PX4 ≥ 1.17).
- `0002` Also subscribe to `vehicle_local_position` (PX4 1.15).
- `0101` Take off to 2 m above the current position instead of a fixed 0.9 m. This is the team takeoff and was not changed.

**Settings**
- Sim defaults: ceiling `EGO_CEIL=2.5`, ground `EGO_GROUND=0.3`, inflation `EGO_INFLATION=0.4`.
- Solid ceiling (`0010`): the blocked band starts one 0.1 m cell below `EGO_CEIL`, at z = 2.40 with ground 0.3 / ceiling 2.5; inflation is not added to it.
- Hardware alignment: `uav-explorer/hardware.launch.py` `ceil` default raised to 2.5 to match the sim (`4c40036`, `ad0ea6f`).

**Explorer**
- The warehouse sim explorer was added as `sim_exploration_manager` (`uav-explorer/uav_frontier_exploration/uav_frontier_exploration/sim/`), next to the hardware `exploration_manager`.

**Explorer move and hardware upgrade (2026-12-03)**
- The sim explorer moved to its own self-contained package `gazebo-sim/sim_frontier_exploration` (node `sim_exploration_manager`). Its code and all 86 parameter defaults are byte-identical to the old `uav_frontier_exploration/sim/`, which was removed. New run command: `ros2 run sim_frontier_exploration sim_exploration_manager`. `2_user_setup.sh` builds both explorer packages into `$REPO/install`.
- The hardware explorer `uav_frontier_exploration/exploration_manager.py` was upgraded with the sim explorer's logic (persistent explored map, clearance ramp, region blacklist, stuck recovery, escape with reachable-safe-cell check, coverage/quadrant tracking, optional return home and land). Warehouse-specific limits are parameters and are off by default. Safety defaults: `auto_goals=false` (goals only on `/frontier/go_best`), `return_home=false`, `land_on_complete=false`. The hardware topics, the depth freshness check and `/frontier/go_best` are kept. See the [uav-explorer explorer README](../uav-explorer/uav_frontier_exploration/README.md).

**ARM (Jetson)**
- `gz-harmonic` is available for arm64, but `ros-humble-ros-gzharmonic` is amd64-only, so on arm64 `ros_gz` is built from source with `GZ_VERSION=harmonic` in `$WS_ROOT/ros_gz_ws` (step 2b). This is untested on a Jetson.

**WS_ROOT (2026-12-03)**
- Every workspace the sim setup builds or installs (`mavros_ws`, `ros2_ws`, `ego_ws`, `px4_ego_ws`, `PX4-Autopilot`, `ego-planner-ros2-sim`, `ros_proj`, `ros_gz_ws`, `Micro-XRCE-DDS-Agent`, the `.simulation-gazebo` model store) now lives under `WS_ROOT`, the repo's parent, the same rule as the hardware build. An exported `WS_ROOT` overrides it. Nothing in the sim path is hard-coded to `$HOME` anymore (patch `ego-planner-ros2-sim/0004` for the installed launch file). Logs and saved PX4 param backups still go to `~/.ego_sim`, and the Gazebo Fuel download cache stays in `~/.gz`.
