# `sim_frontier_exploration`

Gazebo sim frontier explorer (SEV's warehouse explorer). Moved on 2026-12-03 from `uav-explorer/uav_frontier_exploration/uav_frontier_exploration/sim/`; the code and all parameter defaults are unchanged.

Self-contained: it does not depend on `uav_frontier_exploration`, so hardware changes there cannot break the sim.

```bash
source "$REPO"/install/setup.bash     # built by gazebo-sim/setup/2_user_setup.sh
ros2 run sim_frontier_exploration sim_exploration_manager
```

Publishes `/goal_pose` (automatic goals), `/mode_key` (return home / land `l`), `/explored_map`, `/frontier_markers`. Reads `/drone_0_grid/grid_map/occupancy`, `/drone_0_grid/grid_map/occupancy_inflate`, `/mavros/local_position/odom`.

Warehouse defaults include `map_half` 24, `center_x` 6.0, `interior_limit` 14.5, `goal_box_y` 6.7, `return_home` true, `land_on_complete` true.
