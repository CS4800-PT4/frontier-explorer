# Upstream Patches

Location: `uav-explorer/patches/`

`git format-patch` series applied automatically to third-party repositories during build so EGO-Planner, the PX4 offboard bridge, and Gazebo simulation work cleanly on ROS 2 Humble and PX4 1.15+.

## Contents

### `ego-swarm-ros2/` (Jetson + Gazebo)
- `0001-Fix-goal-handling-for-PX4-SITL-sim.patch` — Fixes goal state handling in `ego_replan_fsm.cpp` so incoming `/goal_pose` updates do not stall or crash the FSM.
- `0002-Allow-map-safety-settings-to-be-set-from-the-environ.patch` — Exposes inflation radius, ground height, and ceiling height through `EGO_INFLATION`, `EGO_GROUND`, and `EGO_CEIL`.
- `0003-Resume-planning-after-a-short-depth-odom-stall.patch` — Recovers cleanly in `grid_map.cpp` and `ego_replan_fsm.cpp` after brief depth or odometry dropouts.
- `0004-Skip-unknown-NaN-inf-depth-pixels-in-the-map.patch` — Prevents `NaN` / `-inf` depth pixels (blank walls or near-field dropouts) from carving false free-space rays through obstacles.
- `0005-Add-a-persistent-obstacle-layer-to-the-grid-map.patch` — `plan_env` `grid_map.h` / `grid_map.cpp`: whole-map obstacle memory that the rolling local window never clears; parameter `grid_map/persistent_obstacles` (default `true`); startup log `[grid_map] persistent obstacle layer ON (<N> voxels)` (wording set by `0012`).
- `0006-Enlarge-the-A-search-pool-to-200x200x80.patch` — `ego_planner` `planner_manager.cpp`: A* pool 100³ → 200×200×80 (±10 m xy, ±4 m z); the persistent layer was tuned with this size.
- `0007-Default-obstacle-inflation-to-0.40-m.patch` — `advanced_param.launch.py`: `EGO_INFLATION` fallback 0.19 → 0.40 (4 cells; opens warehouse aisles wider than ~0.9 m).
- `0008-Widen-the-default-map-to-48-m-in-x-for-the-warehouse.patch` — `single_uav_gazebo.launch.py`: `map_size_x` 40 → 48 m (sim launch only).
- `0009-Default-ground-to-0.3-m-and-ceiling-to-2.0-m.patch` — `advanced_param.launch.py`: `EGO_GROUND` fallback −0.01 → 0.3 and `EGO_CEIL` fallback 2.9 → 2.0 (team sim defaults).
- `0010-Make-the-virtual-ceiling-solid.patch` — `plan_env` `grid_map.cpp`: blocks every cell from the virtual ceiling up, not one 0.1 m layer. The band starts one cell below `EGO_CEIL` (z = 1.9 m for ground 0.3 / ceiling 2.0), so takeoff/hover height must stay below it.
- `0011-Raise-the-default-virtual-ceiling-to-2.5-m.patch` — `advanced_param.launch.py`: `EGO_CEIL` fallback 2.0 → 2.5 so a 2 m takeoff hover sits 0.40 m below the solid band (band starts at z = 2.40 m with ground 0.3).
- `0012-Use-neutral-persistent-obstacle-layer-log-message.patch` — `plan_env` `grid_map.h` / `grid_map.cpp` and related comments: startup log `[grid_map] persistent obstacle layer ON (<N> voxels)`; comment wording only, no behavior change.

### `px4_ego/` (Jetson + Gazebo)
- `0001-Subscribe-to-vehicle_status_v4-for-PX4-1.17.patch` — Subscribes to the updated PX4 `vehicle_status` topic format.
- `0002-Also-subscribe-to-vehicle_local_position-for-PX4-1.1.patch` — Subscribes to `vehicle_local_position` for PX4 1.15 compatibility.
- `0101-Take-off-to-2-m-above-current-position-instead-of-fi.patch` — Commands takeoff relative to current altitude (`z - 2.0 m` in NED) instead of a fixed global altitude.

### `ego-planner-ros2-sim/` (Gazebo only)
- `0001-Default-to-ego-world-optional-headless-Gazebo.patch` — Defaults to the EGO world and adds `GZ_HEADLESS` support.
- `0002-Select-Gazebo-world-and-spawn-pose-from-the-environm.patch` — Selects the Gazebo world (e.g., `default_warehouse`) and spawn pose via environment variables.
- `0003-Re-zero-EKF2-on-the-ground-after-Gazebo-settles.patch` — Adds a `TimerAction` to `px4_sitl_ros2.launch.py` that runs `~/PX4-Autopilot/launch/ekf_ground_rezero.sh` (installed by `2_user_setup.sh` from `gazebo-sim/scripts/`) to clear the SITL height bias.
- `0004-Find-PX4-Gazebo-models-and-sim-scripts-under-WS_ROOT.patch` — `px4_sitl_ros2.launch.py` finds PX4, `$WS_ROOT/ros_proj/gazebo_start` and the Gazebo model store `$WS_ROOT/.simulation-gazebo` from `WS_ROOT` (or its own installed location) instead of `$HOME`.

### `mavros_colcon_ignore.txt` (Gazebo only)
- Lists optional MAVROS sub-packages (`mavros_examples`, `mavros_msgs`, `test_mavros`, `tools`) skipped via `COLCON_IGNORE` when building MAVROS from source in simulation.

## How patches are applied

Do not apply these manually. They are applied automatically onto pinned upstream commits by:
- **Jetson hardware:** `uav-explorer/jetson-runner/02_build.sh` (`ego-swarm-ros2/` + `px4_ego/`)
- **Gazebo simulation:** `gazebo-sim/setup/2_user_setup.sh` (all patch folders + `mavros_colcon_ignore.txt`)
