# `uav_frontier_exploration`

Location: `uav-explorer/uav_frontier_exploration/`

ROS 2 Python (`ament_python`) package implementing autonomous frontier-based exploration along with the hardware camera-mount and vision-odometry relay nodes used on the Jetson.

## Executables (`console_scripts`)

- **`exploration_manager`** — Core frontier exploration node. Consumes EGO-Planner's inflated occupancy cloud, UAV odometry, and depth frame timestamps; detects, filters, and ranks unexplored frontier clusters; publishes a 2D coverage map and RViz markers; and sends the best frontier to `/goal_pose` when triggered via `/frontier/go_best`.
- **`extrinsic_node`** — Publishes the camera-to-body extrinsic transform (`/vins_estimator/extrinsic`) required by EGO-Planner on hardware.
- **`vision_relay`** — Relays ZED odometry (`/zed/zed_node/odom`) to MAVROS (`/mavros/vision_pose/pose_cov`) for PX4 EKF2 indoor position fusion.

## Package modules

| Module | Responsibility |
|---|---|
| `exploration_manager.py` | ROS 2 node owning subscriptions, timer loop, goal dispatch, failure tracking, and publishing. |
| `frontier.py` | Data classes for frontier candidates and scored frontiers. |
| `frontier_detector.py` | `MapView` (2D occupancy projection, ray-swept free space, and free/occupied/unknown queries) and `FrontierDetector` (BFS clustering of free cells bordering unknown space). |
| `frontier_filter.py` | Drops candidates inside obstacles, within safety clearance, outside map edge margin, or near failed goals. |
| `frontier_ranker.py` | Scores remaining frontier clusters by information gain and distance. |
| `goal_selector.py` | Picks the top-scoring frontier and builds a `geometry_msgs/PoseStamped` target. |
| `frontier_visualizer.py` | Publishes RViz `MarkerArray` visuals (`/frontier/markers`) for frontier cells, clusters, and the selected goal. |
| `metrics_tracker.py` | Tracks explored area, path length, goals sent, and failures. |
| `mount.py` | Camera-to-body rotation and quaternion math used by `extrinsic_node`. |
| `extrinsic_node.py` / `vision_relay.py` | Hardware extrinsic publisher and ZED-to-MAVROS odometry relay nodes. |

## ROS 2 interface

- **Subscribed topics:**
  - `/drone_0_grid/grid_map/occupancy_inflate` (`sensor_msgs/PointCloud2`, param `cloud_topic`)
  - `/mavros/local_position/odom` (`nav_msgs/Odometry`, param `odom_topic`)
  - `/depth_camera_bestef` (`sensor_msgs/Image`, param `depth_topic`; set to `none` to disable freshness checks; overridden to `/zed/zed_node/depth/depth_registered` on hardware)
- **Published topics:**
  - `/frontier/map` (`nav_msgs/OccupancyGrid`) — 2D explored coverage map
  - `/frontier/best_goal` (`geometry_msgs/PoseStamped`) — best frontier preview for RViz
  - `/frontier/markers` (`visualization_msgs/MarkerArray`) — frontier cells, clusters, and target markers
  - `/frontier/status` (`std_msgs/String`) — concise exploration metrics summary
  - `/goal_pose` (`geometry_msgs/PoseStamped`, param `goal_topic`) — goal sent to EGO-Planner when triggered
- **Service:**
  - `/frontier/go_best` (`std_srvs/srv/Trigger`) — publishes the current best frontier to `/goal_pose` once

## Key parameters (`exploration_manager`)

| Parameter | Default | Meaning |
|---|---|---|
| `frame_id` / `goal_z` | `'map'` / `1.0` | Output frame and flight altitude (m) for goals and markers. |
| `map_size_x` / `map_size_y` / `resolution` | `40.0` / `40.0` / `0.1` | 2D coverage grid bounds and cell size (m); match EGO's map size (`10.0` on Jetson). |
| `band_low` / `band_high` | `0.7` / `1.3` | Vertical height band (m) used when projecting obstacles into 2D. |
| `fov_deg` / `max_range` / `min_sweep_z` | `73.0` / `4.0` / `0.5` | Camera FOV (deg), ray sweep range (m), and minimum altitude to mark free space. |
| `min_frontier_size` / `split_size` | `8` / `2.0` | Minimum cells per cluster and max cluster span before splitting (m). |
| `min_goal_dist` / `clearance` / `edge_margin` | `1.0` / `0.3` / `1.0` | Goal filtering thresholds (m). |
| `arrive_dist` / `max_yaw_rate` / `depth_max_age` / `rate` | `0.6` / `0.5` / `0.3` / `2.0` | Arrival radius (m), yaw-rate sweep guard (rad/s), depth freshness limit (s), and timer rate (Hz). |

## Build and run

```bash
source /opt/ros/humble/setup.bash
colcon build --base-paths uav-explorer/uav_frontier_exploration --packages-select uav_frontier_exploration --symlink-install
source install/setup.bash

# Run exploration_manager standalone (with EGO-Planner + MAVROS already running)
ros2 run uav_frontier_exploration exploration_manager

# Trigger one frontier goal send to EGO-Planner
ros2 service call /frontier/go_best std_srvs/srv/Trigger {}
```

## Upgraded hardware explorer (2026-12-03)

`exploration_manager` now uses the exploration logic of SEV's sim explorer, which moved to its own package `gazebo-sim/sim_frontier_exploration` (node `sim_exploration_manager`). The ported modules are in `uav_frontier_exploration/explored/`. The older modules at the top level (`frontier_detector.py` with `MapView`, etc.) are no longer used by the node and are kept only for reference.

**What the hardware explorer gained**

- **Persistent explored map** from EGO's occupancy cloud, plus the inflated cloud (`include_inflated_obstacles`, default `true`). It is published on `/frontier/map` and on `/explored_map`.
- **Clearance ramp:** starts at `clearance_start` and rises to `clearance` after `clearance_ramp_s` or `clearance_ramp_explored`.
- **Region blacklist:** failed or stuck goal regions are blacklisted, with attempt and time limits. Goals where the drone never moved get a temporary blacklist only.
- **Stuck recovery** (a short goal away from a wall) and **escape** to a reachable safe cell. Both only send goals when `auto_goals=true`; in manual mode they are only logged.
- **Reachable, clearance and snap-inward goal checks**, plus step goals capped at `max_step` along a safe path.
- **Coverage and quadrant tracking** in the status line.
- **Optional return home and land** on completion.

**Safety defaults for the real drone**

| Parameter | Hardware default | Meaning |
|---|---|---|
| `auto_goals` | `false` | `false`: goals go to EGO only when `/frontier/go_best` is called. The best goal is previewed on `/frontier/best_goal`. `true`: the explorer sends goals by itself, as in the sim. |
| `return_home` | `false` | Fly back to the first odom pose when exploration completes. |
| `land_on_complete` | `false` | Send `l` on `/mode_key` (land) after returning / on completion. |
| `map_size_x` / `map_size_y` | `40.0` / `40.0` | Explored-map extent: a square centred on the odom origin with side `max(map_size_x, map_size_y)`. These are the same params `hardware.launch.py` and `06_run_demo.sh` already pass (the Jetson demo uses 10 m), so the explorer map follows the EGO map size. |
| `edge_margin` | `1.0` | Stay this far inside the map edge. |
| `interior_limit`, `interior_hard`, `interior_limit_y`, `interior_hard_y`, `frontier_box`, `frontier_box_y`, `goal_box`, `goal_box_y`, `goal_rmax` | `1e6` (off) | Warehouse box/interior limits from the sim. Off on hardware so a real drone is not boxed into the warehouse. Set them to bound the flight area if wanted. |
| `center_x` / `center_y` | `0.0` / `0.0` | Centre of those limits. |
| `center_weight`, `perim_penalty`, `ranker_perim_weight`, `snap_center_weight` | `0.0` | Centre/perimeter preferences from the warehouse sim, off on hardware. |
| `include_inflated_obstacles` | `true` | Also mark EGO's inflated cloud as occupied. |
| `clearance` / `clearance_start` | `0.4` / `0.3` | Clearance from mapped obstacles (full / early). |

**Kept from the old hardware node:** topic defaults (`cloud_topic` accepted as an alias of `inflate_topic`, `odom_topic`, `goal_topic`, `depth_topic`), the depth freshness check (`depth_max_age`, `depth_topic:=none` disables it), the yaw-rate and minimum-altitude sweep guards (`max_yaw_rate`, `min_sweep_z`), frame `map`, goal height `goal_z` 1.0, and `/frontier/go_best`. If a `go_best` call comes while the last sent goal was not reached (farther than `arrive_dist` 0.6 m), that goal's region is blacklisted and the best frontier is picked again.

Old parameter names still accepted: `resolution` (= `map_res`, 0.1), `max_range` (= `sensor_range`, 4.0), `goal_z` (= `flight_z`, 1.0), `cloud_topic`. `min_goal_dist`, `rate`, `band_low`, `band_high` and `split_size` are declared so old command lines still start, but no longer used (`frontier_max_cluster` 2.0 replaces `split_size`; obstacle height band is `obstacle_z_min` 0.5 / `obstacle_z_max` 2.5).

**Run**

```bash
# Default: manual, goals only on /frontier/go_best
ros2 run uav_frontier_exploration exploration_manager
ros2 service call /frontier/go_best std_srvs/srv/Trigger {}

# Automatic goals (sim-style), optionally return home and land when done
ros2 run uav_frontier_exploration exploration_manager --ros-args -p auto_goals:=true
ros2 run uav_frontier_exploration exploration_manager --ros-args -p auto_goals:=true -p return_home:=true -p land_on_complete:=true
```
