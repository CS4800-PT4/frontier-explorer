from rclpy.duration import Duration
# ExplorationManager (hardware): persistent explored map -> frontiers -> filter -> rank -> goal.
# Upgraded 2026-12-03 with the sim explorer's logic (gazebo-sim/sim_frontier_exploration): persistent
# explored map, clearance ramp, region blacklist, stuck recovery / escape, reachable-safe-cell check,
# coverage / quadrant tracking and optional return-home-and-land. Warehouse-specific limits are
# parameters and are OFF on hardware. Safety: goals go to EGO only on /frontier/go_best unless
# auto_goals:=true, and return_home / land_on_complete default to false.

import math
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy
from nav_msgs.msg import OccupancyGrid, Odometry
from sensor_msgs.msg import Image, PointCloud2
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import String
from std_srvs.srv import Trigger
from rclpy.qos import qos_profile_sensor_data

from .explored.explored_map import ExploredMap
from .explored.frontier_detector import FrontierDetector
from .explored.frontier_filter import FrontierFilter
from .explored.frontier_ranker import FrontierRanker
from .explored.goal_selector import GoalSelector
from .explored.metrics_tracker import MetricsTracker
from .frontier_visualizer import FrontierVisualizer


class ExplorationManager(Node):
    def __init__(self):
        super().__init__('exploration_manager')
        p = self.declare_parameter
        p('frame_id', 'map')                 # hardware default (sim explorer uses 'odom')
        p('occupancy_topic', '/drone_0_grid/grid_map/occupancy')
        p('cloud_topic', '')          # old hardware name for the inflated cloud; non-empty overrides inflate_topic
        p('inflate_topic', '/drone_0_grid/grid_map/occupancy_inflate')
        p('odom_topic', '/mavros/local_position/odom')
        # Map extent: square centred on the odom origin, side = max(map_size_x, map_size_y), the same
        # params hardware.launch.py / 06_run_demo.sh already pass (40 m default, 10 m on the Jetson demo).
        p('map_size_x', 40.0)
        p('map_size_y', 40.0)
        p('map_res', 0.1)            # hardware default resolution (sim: 0.2); param name 'resolution' also accepted
        p('resolution', 0.1)
        p('center_x', 0.0)           # centre of the interior/box limits; 0 = odom origin
        p('center_y', 0.0)
        p('frontier_max_cluster', 2.0)  # split frontier rings into <= this m pieces (old hardware split_size 2.0)
        p('edge_margin', 1.0)          # old hardware default: stay this far inside the map edge
        p('clearance', 0.4)          # clearance from mapped obstacles (old hardware default 0.3)
        p('clearance_start', 0.3)    # early clearance (ramp up to 'clearance'); old hardware clearance 0.3
        p('clearance_ramp_s', 60.0)  # use start clearance until this many s ...
        p('clearance_ramp_explored', 0.05)  # ... or until explored fraction exceeds this
        p('min_frontier_size', 8)    # hardware default (sim: 3)
        p('fov_deg', 73.0)           # hardware default; hardware.launch.py overrides from ZED intrinsics
        p('sensor_range', 4.0)       # hardware default (old name max_range)
        p('max_range', 4.0)
        p('flight_z', 1.0)           # goal height; hardware default goal_z 1.0 (old name goal_z)
        p('goal_z', 1.0)
        p('obstacle_z_min', 0.5)    # ignore floor/noise (old hardware min_sweep_z 0.5)
        p('obstacle_z_max', 2.5)
        p('min_sweep_z', 0.5)       # don't mark free space while the drone is below this (old hardware)
        p('info_weight', 1.0)
        p('dist_weight', 2.0)
        p('turn_weight', 0.5)
        p('reach_dist', 1.0)
        p('stuck_timeout', 8.0)
        p('alt_goal_min_sep', 3.0)    # after blacklist, next goal >= this far from failed one
        p('danger_dist', 0.3)         # occupied this close to drone counts as contact
        p('trap_dist', 0.8)           # direction blocked if occupied within this
        p('trap_dirs', 7)             # escape only if >= this many of 8 dirs blocked
        p('danger_min_cells', 3)      # ignore 1-2 noisy cells
        p('max_escapes', 2)
        p('escape_cooldown', 30.0)
        p('blacklist_radius', 2.0)
        p('region_radius', 2.5)       # attempts on goals within this of each other = same region
        p('region_max_attempts', 3)   # re-picks of a region without reaching it -> blacklist
        p('region_max_time', 25.0)    # total s spent on a region without reaching it -> blacklist
        p('region_bl_radius', 3.0)    # disk blacklisted around a dead region
        p('near_goal_stall_dist', 1.5)  # near-wall stall: within this of goal...
        p('near_goal_stall_s', 5.0)     # ...with no progress for this long -> blacklist
        p('snap_radius', 1.2)        # pull goal back from frontier edge up to this
        p('max_step', 5.0)           # cap each published goal (m along safe path)
        p('center_weight', 0.0)      # prefer frontiers toward the centre; 0 = off on hardware
        p('wall_weight', 7.0)        # penalty for frontiers lying along a wall face
        p('wall_hug_dist', 1.2)      # drone this close to occupied ...
        p('wall_hug_s', 6.0)         # ... for this long while exploring -> blacklist + push inward
        p('wall_hug_center_boost', 3.0)  # centre weight multiplier for the next pick
        p('long_complete_cycles', 60)  # complete anyway after this many empty cycles
        p('min_run_time', 90.0)     # never complete before this (s)
        p('min_goal_interval', 3.0)
        p('cycle_period', 1.0)
        p('complete_cycles', 10)
        p('min_explored_fraction', 0.85)
        p('soft_explored_fraction', 0.75)  # complete after long_complete empty cycles if >= this
        p('empty_give_up_cycles', 90)      # complete regardless of % after this many empty cycles
        p('flight_z_max', 1.7)      # caps the goal height
        p('return_home', False)     # hardware safety default: no automatic return home
        p('land_on_complete', False)  # hardware safety default: no automatic land on /mode_key
        p('home_timeout', 240.0)
        p('home_stall_s', 20.0)       # no >0.5 m progress this long = one stall
        p('home_max_stalls', 6)       # re-sends before land-in-place
        # Warehouse box/interior limits: OFF on hardware (1e6 = unlimited). Set them to bound a real drone.
        p('goal_box', 1.0e6)          # published goals clamped to +-this square around the centre
        p('goal_rmax', 1.0e6)         # ...and this radius (rounds corners)
        p('frontier_box', 1.0e6)      # frontiers beyond |dx| this are rejected
        p('edge_stuck_band', 1.0)     # pose within this of goal_box ...
        p('edge_stuck_s', 15.0)       # ... with no progress this long -> complete -> home
        p('low_z', 1.0)               # below this while empty-valid ...
        p('low_z_empty_cycles', 20)   # ... for this many cycles -> home
        p('home_republish_s', 3.0)    # re-send home goal this often while returning
        # ---- two-phase interior-first ----
        p('interior_limit', 1.0e6)    # frontiers/goals past this |dx| against a wall = perimeter (banned)
        p('interior_hard', 1.0e6)
        p('interior_limit_y', 1.0e6)  # |dy| past this = perimeter (banned)
        p('interior_hard_y', 1.0e6)   # |dy| past this never a goal
        p('frontier_box_y', 1.0e6)    # frontiers beyond |dy| this rejected
        p('goal_box_y', 1.0e6)        # published goals clamped to +-this in y
        p('edge_stuck_band_y', 0.3)
        # SEV 2026-12-02 stuck recovery + smarter blacklisting
        p('recovery_wall_dist', 0.8)  # drone within this of a mapped wall ...
        p('recovery_step', 1.0)       # ... gets a goal this far straight away from it
        p('recovery_cooldown', 10.0)
        p('recovery_reach', 0.35)
        p('no_move_dist', 0.5)        # moved less than this since goal publish -> temp blacklist only      # anything past this |x|/|y| is never a goal
        p('quadrant_weight', 25.0)    # bonus * (1 - quadrant interior explored)
        p('quadrant_visit_s', 4.0)    # dwell this long inside a quadrant (|x|,|y|>1.5) = attempted
        p('perim_penalty', 0.0)       # per m past perim_start, * (1+wall_frac); 0 = off on hardware
        p('interior_done_frac', 0.80) # interior coverage that counts as done even if a quadrant missed
        p('empty_home_s', 30.0)       # empty interior this long (after min_run_time) -> home
        p('empty_hard_home_s', 60.0)  # empty this long no matter what -> home
        # ---- hardware additions (2026-12-03) ----
        p('auto_goals', False)        # false: send goals to EGO only on /frontier/go_best (hardware default)
        p('goal_topic', '/goal_pose')
        p('depth_topic', '/depth_camera_bestef')   # freshness only; 'none' disables the check
        p('depth_max_age', 0.3)       # depth older than this = stale, no free-space sweep (s)
        p('max_yaw_rate', 0.5)        # no free-space sweep while turning faster (rad/s)
        p('arrive_dist', 0.6)         # go_best: last sent goal farther than this = not reached (m)
        p('min_goal_dist', 1.0)       # accepted for compatibility with the old hardware node
        p('rate', 2.0)                # accepted for compatibility; the cycle uses cycle_period (1 s)
        p('include_inflated_obstacles', True)   # also mark the inflated cloud as occupied (old hardware mapped the inflated cloud)
        p('ranker_perim_start', 1.0e6)  # ranker: distance from origin where the perimeter penalty starts
        p('ranker_perim_weight', 0.0)   # ranker: perimeter penalty weight; 0 = off on hardware
        p('snap_center_weight', 0.0)    # filter: snap goals toward the origin; 0 = off on hardware (sim 0.3)
        p('band_low', 0.7)            # accepted for compatibility with the old hardware node (not used)
        p('band_high', 1.3)           # accepted for compatibility with the old hardware node (not used)
        p('split_size', 2.0)          # accepted for compatibility; frontier_max_cluster is used instead
        g = lambda n: self.get_parameter(n).value

        self.frame_id = g('frame_id')
        res = float(g('map_res')) if float(g('map_res')) != 0.1 else float(g('resolution'))
        side = max(float(g('map_size_x')), float(g('map_size_y')))
        self.map = ExploredMap(side / 2.0, res, g('obstacle_z_min'), g('obstacle_z_max'))
        self.map_half = side / 2.0
        self.detector = FrontierDetector(min_size=g('min_frontier_size'), max_cluster_m=g('frontier_max_cluster'))
        self.filter = FrontierFilter(min_size=g('min_frontier_size'), min_clearance=g('clearance'),
                                     map_half=self.map_half, edge_margin=g('edge_margin'),
                                     blacklist_radius=g('blacklist_radius'),
                                     snap_radius=g('snap_radius'))
        self.filter.snap_center_w = float(g('snap_center_weight'))
        self.ranker = FrontierRanker(g('info_weight'), g('dist_weight'), g('turn_weight'),
                                     center_weight=g('center_weight'), wall_weight=g('wall_weight'),
                                     center=(g('center_x'), g('center_y')),
                                     perim_start=g('ranker_perim_start'),
                                     perim_weight=g('ranker_perim_weight'))
        self.base_center_w = float(g('center_weight'))
        self.wall_hug_dist = float(g('wall_hug_dist'))
        self.wall_hug_s = float(g('wall_hug_s'))
        self.wall_hug_boost = float(g('wall_hug_center_boost'))
        self.wall_hug_since = None
        self.perm_blacklist = []
        self.center_boost_until = None
        self.max_step = float(g('max_step'))
        self.long_complete = int(g('long_complete_cycles'))
        self.min_run_time = float(g('min_run_time'))
        self.soft_explored = float(g('soft_explored_fraction'))
        self.empty_give_up = int(g('empty_give_up_cycles'))
        self.inner_half = self.map_half - float(g('edge_margin'))
        self.goal_box = float(g('goal_box')); self.goal_rmax = float(g('goal_rmax'))
        self.frontier_box = float(g('frontier_box'))
        self.ctr = np.array([float(g('center_x')), float(g('center_y'))])   # SEV 2026-12-02 warehouse centre
        self.edge_band = float(g('edge_stuck_band')); self.edge_stuck_s = float(g('edge_stuck_s'))
        self.low_z = float(g('low_z')); self.low_z_cycles = int(g('low_z_empty_cycles'))
        self.home_republish_s = float(g('home_republish_s'))
        self.edge_since = None; self.edge_ref_d = None; self.home_last_pub = None
        self.start_time = None
        self.int_lim = float(g('interior_limit')); self.int_hard = float(g('interior_hard'))
        self.int_lim_y = float(g('interior_limit_y')); self.int_hard_y = float(g('interior_hard_y'))
        self.frontier_box_y = float(g('frontier_box_y')); self.goal_box_y = float(g('goal_box_y'))
        self.edge_band_y = float(g('edge_stuck_band_y'))
        self.rec_wall = float(g('recovery_wall_dist')); self.rec_step = float(g('recovery_step'))
        self.rec_cool = float(g('recovery_cooldown')); self.rec_reach = float(g('recovery_reach'))
        self.no_move = float(g('no_move_dist'))
        self.recovering = False; self.rec_last = None; self.goal_start_pose = None
        self.quad_w = float(g('quadrant_weight')); self.quad_visit_s = float(g('quadrant_visit_s'))
        self.perim_pen = float(g('perim_penalty')); self.int_done = float(g('interior_done_frac'))
        self.empty_home_s = float(g('empty_home_s')); self.empty_hard_s = float(g('empty_hard_home_s'))
        self.quad_dwell = [0.0, 0.0, 0.0, 0.0]; self.last_cycle_t = None
        self.empty_since = None
        self.target_goal = None
        self.selector = GoalSelector(self.frame_id)
        self.metrics = MetricsTracker()
        self.fov = math.radians(g('fov_deg'))
        self.range = float(g('max_range')) if float(g('max_range')) != 4.0 else float(g('sensor_range'))
        fz = float(g('flight_z')) if float(g('flight_z')) != 1.0 else float(g('goal_z'))
        self.flight_z = min(fz, float(g('flight_z_max')))
        self.visualizer = FrontierVisualizer(self, self.frame_id, self.flight_z)
        self.auto_goals = bool(g('auto_goals'))
        self.min_sweep_z = float(g('min_sweep_z'))
        self.max_yaw_rate = float(g('max_yaw_rate'))
        self.depth_max_age = float(g('depth_max_age'))
        self.arrive_dist = float(g('arrive_dist'))
        self.include_inflated = bool(g('include_inflated_obstacles'))
        self.yaw_rate = 0.0
        self.last_depth = None
        self.sent_goal = None          # last goal actually sent to EGO (x, y)
        self.best = None               # best frontier this cycle (preview on /frontier/best_goal)
        self.valid = []
        depth_topic = g('depth_topic')
        self.depth_check = depth_topic not in ('', 'none')
        self.min_explored = g('min_explored_fraction')
        self.reach_dist = g('reach_dist')
        self.stuck_timeout = g('stuck_timeout')
        self.region_radius = g('region_radius')
        self.region_max_attempts = int(g('region_max_attempts'))
        self.region_max_time = g('region_max_time')
        self.region_bl_radius = g('region_bl_radius')
        self.near_stall_dist = g('near_goal_stall_dist')
        self.near_stall_s = g('near_goal_stall_s')
        self.alt_sep = g('alt_goal_min_sep')
        self.danger_dist = g('danger_dist')
        self.trap_dist = g('trap_dist')
        self.trap_dirs = g('trap_dirs')
        self.danger_min_cells = g('danger_min_cells')
        self.max_escapes = g('max_escapes')
        self.escape_cooldown = g('escape_cooldown')
        self.escape_count = 0
        self.escape_block_until = None
        self.clearance_full = g('clearance')
        self.clearance_start = g('clearance_start')
        self.clearance_ramp_s = g('clearance_ramp_s')
        self.clearance_ramp_explored = g('clearance_ramp_explored')
        self.clearance = self.clearance_start
        self.filter.min_clearance = self.clearance
        self.escaping = False
        self.last_failed = None
        self.min_goal_interval = g('min_goal_interval')
        self.complete_cycles = g('complete_cycles')
        self.return_home = g('return_home')
        self.land_on_complete = g('land_on_complete')
        self.home_timeout = g('home_timeout')
        self.complete_time = None
        self.land_sent = 0

        self.pose = None
        self.yaw = 0.0
        self.home = None
        self.last_xy = None
        self.pending_occ = None
        self.pending_target = None     # manual mode: best frontier not yet sent
        self.pending_step = None       # manual mode: step goal for it (<= max_step along safe path)
        self.inflate_count = 0
        self.current_goal = None       # np.array([x, y])
        self.goal_time = None
        self.progress_ref = None       # (time, dist_to_goal) for stuck detection
        self.regions = []              # dicts: center, attempts, t_first (unreached goal regions)
        self.region_cur = None
        self.empty_cycles = 0
        self.complete = False

        odom_qos = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT,
                              history=HistoryPolicy.KEEP_LAST, depth=10)
        map_qos = QoSProfile(reliability=ReliabilityPolicy.RELIABLE,
                             history=HistoryPolicy.KEEP_LAST, depth=1,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        inflate_topic = g('cloud_topic') or g('inflate_topic')
        self.create_subscription(PointCloud2, g('occupancy_topic'), self.on_occupancy, 10)
        self.create_subscription(PointCloud2, inflate_topic, self.on_inflate, 10)
        self.create_subscription(Odometry, g('odom_topic'), self.on_odom, odom_qos)
        if self.depth_check:
            # raw=True: never decode the image, only its arrival time matters
            self.create_subscription(Image, depth_topic, self.on_depth, qos_profile_sensor_data, raw=True)
        self.goal_pub = self.create_publisher(PoseStamped, g('goal_topic'), 10)
        self.mode_pub = self.create_publisher(String, '/mode_key', 10)
        self.map_pub = self.create_publisher(OccupancyGrid, '/explored_map', map_qos)
        self.hw_map_pub = self.create_publisher(OccupancyGrid, '/frontier/map', 1)
        self.best_pub = self.create_publisher(PoseStamped, '/frontier/best_goal', 1)
        self.status_pub = self.create_publisher(String, '/frontier/status', 1)
        self.create_service(Trigger, '/frontier/go_best', self.go_best_callback)
        self.create_timer(g('cycle_period'), self.run_exploration_cycle)
        self.create_timer(0.2, self.update_free)
        self.get_logger().info(f'ExplorationManager (hardware, upgraded) started: auto_goals={self.auto_goals} '
                               f'return_home={self.return_home} land_on_complete={self.land_on_complete} '
                               f'map {2*self.map_half:.0f} m')

    # ---------------- callbacks ----------------
    def on_occupancy(self, msg):
        pts = self._xyz(msg)
        if pts is not None:
            self.map.mark_occupied(pts)

    def on_inflate(self, msg):
        self.inflate_count += 1   # sanity only: confirms EGO is alive
        if self.include_inflated:
            pts = self._xyz(msg)
            if pts is not None:
                self.map.mark_occupied(pts)

    def on_depth(self, raw_msg):
        # Only record WHEN a depth frame arrived (image is never decoded)
        self.last_depth = self.get_clock().now().nanoseconds * 1e-9

    def depth_fresh(self) -> bool:
        """True if a depth frame came in within depth_max_age (or the check is off)."""
        if not self.depth_check:
            return True
        if self.last_depth is None:
            return False
        now = self.get_clock().now().nanoseconds * 1e-9
        return now - self.last_depth < self.depth_max_age

    def on_odom(self, msg):
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        self.pose = np.array([p.x, p.y, p.z])
        self.yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        self.yaw_rate = float(msg.twist.twist.angular.z)
        self.map.pose = (p.x, p.y, p.z, self.yaw)
        if self.home is None:
            self.home = self.pose.copy()
        if self.last_xy is not None:
            self.metrics.distance_traveled += float(np.linalg.norm(self.pose[:2] - self.last_xy))
        self.last_xy = self.pose[:2].copy()

    def update_free(self):
        # Old hardware guards kept: no sweep on the ground, while turning fast, or with stale depth
        if self.pose is None:
            return
        if self.pose[2] < self.min_sweep_z:
            return
        if abs(self.yaw_rate) > self.max_yaw_rate:
            return
        if not self.depth_fresh():
            return
        self.map.mark_free(self.pose[0], self.pose[1], self.yaw, self.fov, self.range)

    # ---------------- main cycle ----------------
    def run_exploration_cycle(self):
        now = self.get_clock().now()
        grid_msg = self.map.to_msg(now.to_msg(), self.frame_id)
        self.map_pub.publish(grid_msg)        # /explored_map (sim explorer topic)
        self.hw_map_pub.publish(grid_msg)     # /frontier/map (hardware topic, used by 06_run_demo / RViz)
        if self.pose is None:
            self.get_logger().info('Waiting for odom...', throttle_duration_sec=5.0)
            return
        self.metrics.update(self.map.explored_fraction())
        if self.start_time is None:
            self.start_time = now
        if self.complete:
            self._return_and_land(now)
            return

        grid, origin, res = self.map.grid, self.map.origin, self.map.res
        if self.auto_goals and self._escape_if_needed(now):
            return
        frontiers = self.detector.detect(grid, origin, res, self.pose)
        # clearance ramp: loose at start, full once warmed up
        el = (now - self.start_time).nanoseconds / 1e9
        want = self.clearance_full if (el >= self.clearance_ramp_s or
                self.map.explored_fraction() >= self.clearance_ramp_explored) else self.clearance_start
        if want != self.clearance:
            self.get_logger().info(f'Clearance {self.clearance:.2f} -> {want:.2f} m (t={el:.0f}s)')
            self.clearance = want
            self.filter.min_clearance = want
        # wall-hug watchdog (exploring only): sliding along a wall face -> kill that segment
        forced_inward = False
        hug = self._wall_dist(grid, origin, res) < self.wall_hug_dist
        if hug and self.current_goal is not None:
            if self.wall_hug_since is None:
                self.wall_hug_since = now
            elif (now - self.wall_hug_since).nanoseconds / 1e9 > self.wall_hug_s:
                tgt = self.target_goal if self.target_goal is not None else self.current_goal
                self._blacklist_region(tgt, f'wall hug {self.wall_hug_s:.0f}s near ({self.pose[0]:.1f}, {self.pose[1]:.1f})')
                self._blacklist_region(self.pose[:2].copy(), 'wall hug segment')
                self.center_boost_until = now
                self.wall_hug_since = None
                self.current_goal = None
                self.goal_time = None
                forced_inward = True
        else:
            self.wall_hug_since = None
        boosted = self.center_boost_until is not None and \
            (now - self.center_boost_until).nanoseconds / 1e9 < 15.0
        taper = 0.3 if self.map.explored_fraction() >= 0.45 else 1.0
        self.ranker.center_weight = self.base_center_w * (self.wall_hug_boost if boosted else taper)
        if forced_inward:
            self.get_logger().warn(f'WALL HUG -> inward pick, center_weight x{self.wall_hug_boost:.0f} for 15s')
        valid = self.filter.filter(frontiers, grid, origin, res, self.pose)
        fb = self.frontier_box
        base = [v for v in valid if abs(float(v.position[0]) - self.ctr[0]) <= fb and abs(float(v.position[1]) - self.ctr[1]) <= self.frontier_box_y
                and float(np.hypot(v.position[0] - self.ctr[0], v.position[1] - self.ctr[1])) <= self.goal_rmax]
        valid = [v for v in base if self._is_interior(v, origin, res)]
        # NO BOOTSTRAP: non-interior goals are wall/outside brick — never publish them
        self._track_quadrants(now)
        # edge-stuck watchdog: hugging the outer limit with no progress -> go home
        px, py = float(self.pose[0]), float(self.pose[1])
        at_edge = (abs(px - self.ctr[0]) >= self.goal_box - self.edge_band or
                   abs(py - self.ctr[1]) >= self.goal_box_y - self.edge_band_y)
        dg = float(np.linalg.norm(self.pose[:2] - self.current_goal)) if self.current_goal is not None else None
        if at_edge:
            if self.edge_since is None or (dg is not None and self.edge_ref_d is not None and dg < self.edge_ref_d - 0.5):
                self.edge_since, self.edge_ref_d = now, dg
            elif (now - self.edge_since).nanoseconds / 1e9 > self.edge_stuck_s and not valid and \
                    (now - self.start_time).nanoseconds / 1e9 >= self.min_run_time:
                self._force_complete(now, f'edge stuck {self.edge_stuck_s:.0f}s at ({px:.1f}, {py:.1f})')
                return
        else:
            self.edge_since, self.edge_ref_d = None, None
        scored = self._interior_rank(valid, self.current_goal)
        self.get_logger().info(
            f'PHASE1 interior quads={self._quad_str()} '
            f'explored={self.map.explored_fraction()*100:.1f}% frontiers={len(frontiers)} '
            f'valid={len(valid)} inflate_msgs={self.inflate_count}', throttle_duration_sec=3.0)
        self.best = scored[0].frontier if scored else None
        self.valid = valid
        self.visualizer.publish_markers(valid, self.best, self.map)
        self._publish_hardware_outputs(now)

        if not scored:
            self.empty_cycles += 1
            if self.empty_since is None:
                self.empty_since = now
            empty_s = (now - self.empty_since).nanoseconds / 1e9
            frac = self._inner_fraction()
            run = (now - self.start_time).nanoseconds / 1e9
            self.current_goal = None
            self.target_goal = None
            self.pending_step = None       # no usable frontier: go_best reports 'no usable frontier'
            self.pending_target = None
            quads_ok = all(q >= self.quad_visit_s for q in self.quad_dwell)
            # one-shot retry: drop TEMP (non-wall) blacklist after 10 s empty; wall bans stay forever
            if self.empty_cycles == 10 and len(self.filter.blacklist) > len(self.perm_blacklist):
                n = len(self.filter.blacklist)
                self.filter.blacklist[:] = [np.array(b) for b in self.perm_blacklist]
                self.regions = []
                self.get_logger().warn(f'EMPTY INTERIOR 10s -> retry: cleared {n - len(self.filter.blacklist)} '
                                       f'temp pts, kept {len(self.perm_blacklist)} PERMANENT wall pts')
            why = None
            if run >= self.min_run_time and empty_s >= 10.0 and (quads_ok or frac >= self.int_done):
                why = 'interior done (all quadrants)' if quads_ok else 'interior coverage reached'
            elif run >= self.min_run_time and empty_s >= self.empty_home_s and \
                    (self.map.explored_fraction() >= 0.05 or self.inflate_count >= 200):
                why = f'no interior frontiers {empty_s:.0f}s'
            elif empty_s >= self.empty_hard_s and (self.map.explored_fraction() >= 0.10 or run >= 180.0):
                why = f'no interior frontiers {empty_s:.0f}s (hard cap)'
            if self.empty_cycles % 5 == 0:
                self.get_logger().warn(f'PHASE1 empty interior {empty_s:.0f}s, inner {frac*100:.1f}%, '
                                       f'quads={self._quad_str()} run={run:.0f}s')
            if why is not None:
                self.get_logger().info(f'PHASE2 DONE -> home ({why}) dist={self.metrics.distance_traveled:.1f} m '
                                       f'failed={self.metrics.failed_goals}')
                self._force_complete(now, why)
            return
        self.empty_since = None
        self.empty_cycles = 0

        need_new = self.current_goal is None
        reason = 'first'
        if self.current_goal is not None:
            d = float(np.linalg.norm(self.pose[:2] - self.current_goal))
            tgt = self.target_goal if self.target_goal is not None else self.current_goal
            still_frontier = any(np.linalg.norm(f.position - tgt) < 1.5 for f in valid)
            t_ref, d_ref = self.progress_ref
            if d < d_ref - 0.5:
                self.progress_ref = (now, d)
            stalled_s = (now - self.progress_ref[0]).nanoseconds / 1e9
            dt_goal = float(np.linalg.norm(self.pose[:2] - tgt))
            reg = self.region_cur
            reg_time = (now - reg['t_first']).nanoseconds / 1e9 if reg is not None else 0.0
            moved = self.goal_start_pose is None or \
                float(np.linalg.norm(self.pose[:2] - self.goal_start_pose)) >= self.no_move   # SEV
            perm = None if moved else False   # never moved -> temporary blacklist only
            if self.recovering:
                # SEV stuck recovery goal in flight: done when reached or timed out
                if d < self.rec_reach or stalled_s > self.stuck_timeout:
                    self.get_logger().warn(f'STUCK RECOVERY {"done" if d < self.rec_reach else "timed out"} '
                                           f'at ({self.pose[0]:.2f}, {self.pose[1]:.2f})')
                    self.recovering = False
                    self.current_goal = None; self.goal_time = None
                return
            if d >= self.reach_dist and stalled_s > min(self.near_stall_s, self.stuck_timeout) and \
                    (rec_goal := self._stuck_recovery_goal(now)) is not None:
                if tgt is not None:   # temp only: the drone was pinned, the goal may be fine
                    self._blacklist_region(tgt, f'stuck by wall, recovering (no progress {stalled_s:.0f}s)',
                                           permanent=False)
                if not self.auto_goals:
                    # manual mode: report, don't move the drone by itself
                    self.get_logger().warn('STUCK near wall (manual mode: no recovery goal sent)',
                                           throttle_duration_sec=5.0)
                    return
                self._publish(rec_goal, now)
                self.recovering = True
                self.target_goal = None
                return
            if d < self.reach_dist and dt_goal < self.reach_dist + 0.5:
                need_new, reason = True, 'reached'
                self._region_clear(tgt)
            elif d < self.reach_dist:
                need_new, reason = True, 'reached'   # step goal reached; region keeps counting
            elif dt_goal < self.near_stall_dist and stalled_s > self.near_stall_s:
                self._blacklist_region(tgt, f'near-wall stall {stalled_s:.0f}s at {dt_goal:.1f} m', permanent=perm)
                need_new, reason = True, 'stuck'
            elif stalled_s > self.stuck_timeout:
                self._blacklist_region(tgt, f'no progress {stalled_s:.0f}s ({d:.1f} m to goal)', permanent=perm)
                need_new, reason = True, 'stuck'
            elif reg is not None and reg_time > self.region_max_time:
                self._blacklist_region(tgt, f'region unreached after {reg_time:.0f}s', permanent=perm)
                need_new, reason = True, 'stuck'
            elif not still_frontier:
                need_new, reason = True, 'frontier gone'
        if not need_new:
            return
        if self.goal_time is not None and \
                (now - self.goal_time).nanoseconds / 1e9 < self.min_goal_interval:
            return

        best = scored[0].frontier
        if reason == 'stuck' or self.last_failed is not None:
            # alternate frontier well away from the failed goal, no hysteresis
            alt = self.filter.filter(frontiers, grid, origin, res, self.pose,
                                     avoid=self.last_failed, avoid_radius=self.alt_sep)
            alt = [v for v in alt if self._is_interior(v, origin, res)]
            scored = self._interior_rank(alt, None)
            if not scored:   # nothing far enough: fall back to the interior list
                scored = self._interior_rank(valid, None)
            if not scored:
                self.current_goal = None
                return
            best = scored[0].frontier
            self.last_failed = None
        if not self.auto_goals:
            # Manual mode (hardware default): only preview the best goal on /frontier/best_goal.
            # Nothing is sent to EGO and no region attempt is counted until /frontier/go_best.
            self.best = best
            self.pending_target = best.position.copy()
            step = best.position
            if best.path_len > self.max_step:
                self.filter.filter([best], grid, origin, res, self.pose)
                s = self.filter.step_toward(best.goal_cell, self.max_step, origin, res)
                if s is not None:
                    step = s
            self.pending_step = np.array(step[:2], dtype=float)
            return
        # region attempt tracking: wall frontiers regenerate slightly offset, so count re-picks
        reg = self._region_attempt(best.position, now)
        if reg['attempts'] > self.region_max_attempts:
            self._blacklist_region(best.position,
                                   f"re-picked {reg['attempts'] - 1}x without reaching")
            self.current_goal = None
            return   # next cycle picks a different frontier (or completes via empty path)
        self.target_goal = best.position.copy()
        step = best.position
        if best.path_len > self.max_step:
            # recompute the BFS field for this pose so the walk is consistent
            self.filter.filter([best], grid, origin, res, self.pose)
            s = self.filter.step_toward(best.goal_cell, self.max_step, origin, res)
            if s is not None:
                step = s
        self._publish(step, now)
        self.get_logger().info(f'Step goal {step[0]:.2f}, {step[1]:.2f}')
        self.get_logger().info(
            f'Goal ({reason}): {best.position[0]:.2f}, {best.position[1]:.2f} '
            f'path={best.path_len:.1f} m unknown={best.unknown_nearby}')

    # ---------------- two-phase helpers ----------------
    def _is_interior(self, f, origin, res):
        x, y = float(f.position[0]), float(f.position[1])
        gr, gc = f.goal_cell
        out = abs(x - self.ctr[0]) > self.int_lim or abs(y - self.ctr[1]) > self.int_lim_y   # SEV separate x/y
        if out:
            # past interior_limit = brick / outside — never a goal (shelves sit well inside)
            if float(getattr(f, 'wall_frac', 0.0)) > 0.10:
                if not self.filter.is_blacklisted(x, y):
                    self.filter.add_blacklist(np.array([x, y]))
                    self.perm_blacklist.append(np.array([x, y]))
                    self.get_logger().warn(f'PERIMETER BAN ({x:.1f}, {y:.1f}) wall_frac={f.wall_frac:.2f}',
                                           throttle_duration_sec=2.0)
            return False
        if f.cells:
            arr = np.array(f.cells)
            fx = origin[0] + (arr[:, 1] + 0.5) * res
            fy = origin[1] + (arr[:, 0] + 0.5) * res
            if float(np.mean((np.abs(fx - self.ctr[0]) > self.int_hard) | (np.abs(fy - self.ctr[1]) > self.int_hard_y))) > 0.5:
                return False   # frontier itself is mostly the outer rim
        return True

    @staticmethod
    def _quad(x, y):
        return (0 if x >= 0 else 1) if y >= 0 else (3 if x >= 0 else 2)

    def _track_quadrants(self, now):
        if self.last_cycle_t is not None:
            dt = min(2.0, (now - self.last_cycle_t).nanoseconds / 1e9)
            x, y = float(self.pose[0]) - self.ctr[0], float(self.pose[1]) - self.ctr[1]
            if abs(x) > 1.5 and abs(y) > 1.5:
                self.quad_dwell[self._quad(x, y)] += dt
        self.last_cycle_t = now

    def _quad_frac(self):
        m = self.map
        L = int(round(self.int_lim / m.res)); Ly = int(round(self.int_lim_y / m.res))
        cr = m.n // 2 + int(round(self.ctr[1] / m.res)); cc = m.n // 2 + int(round(self.ctr[0] / m.res))
        out = []
        for q in range(4):
            rs = slice(cr, min(m.n, cr + Ly)) if q in (0, 1) else slice(max(0, cr - Ly), cr)
            cs = slice(cc, min(m.n, cc + L)) if q in (0, 3) else slice(max(0, cc - L), cc)
            sub = m.grid[rs, cs]
            out.append(float(np.count_nonzero(sub != -1)) / max(1, sub.size))
        return out

    def _quad_str(self):
        qf = self._quad_frac()
        return '[' + ' '.join(f'Q{i}:{qf[i]*100:.0f}%{"*" if self.quad_dwell[i] >= self.quad_visit_s else ""}'
                              for i in range(4)) + ']'

    def _interior_rank(self, valid, current_goal):
        from .explored.frontier import ScoredFrontier
        scored = self.ranker.rank(valid, self.pose, self.yaw, current_goal)
        if not scored:
            return scored
        qf = self._quad_frac()
        out = []
        for sf in scored:
            f = sf.frontier
            x, y = float(f.position[0]), float(f.position[1])
            q = self._quad(x, y)
            bonus = self.quad_w * (1.0 - qf[q])
            if self.quad_dwell[q] < self.quad_visit_s:
                bonus += 0.5 * self.quad_w      # never-attempted quadrant
            over = max(0.0, max(abs(x), abs(y)) - 8.0)
            pen = self.perim_pen * over * (1.0 + float(getattr(f, 'wall_frac', 0.0)))
            out.append(ScoredFrontier(f, sf.score + bonus - pen))
        out.sort(key=lambda s: s.score, reverse=True)
        return out

    def _wall_dist(self, grid, origin, res, rad=2.0):
        r0 = int(np.floor((self.pose[1] - origin[1]) / res))
        c0 = int(np.floor((self.pose[0] - origin[0]) / res))
        k = int(np.ceil(rad / res))
        h, w = grid.shape
        r1, r2, c1, c2 = max(0, r0 - k), min(h, r0 + k + 1), max(0, c0 - k), min(w, c0 + k + 1)
        rs, cs = np.nonzero(grid[r1:r2, c1:c2] == 100)
        if rs.size == 0:
            return float('inf')
        return float(np.min(np.hypot(rs + r1 - r0, cs + c1 - c0)) * res)

    def _region_attempt(self, xy, now):
        for r in self.regions:
            if np.linalg.norm(r['center'] - xy) < self.region_radius:
                if self.region_cur is not r:
                    r['attempts'] += 1
                self.region_cur = r
                return r
        r = {'center': np.array(xy[:2], dtype=float), 'attempts': 1, 't_first': now}
        self.regions.append(r)
        self.region_cur = r
        return r

    def _region_clear(self, xy):
        self.regions = [r for r in self.regions if np.linalg.norm(r['center'] - xy) >= self.region_radius]
        self.region_cur = None

    def _blacklist_region(self, xy, why, permanent=None):
        xy = np.array(xy[:2], dtype=float)
        if permanent is None:   # wall / perimeter related -> never cleared
            permanent = ('wall' in why) or abs(xy[0] - self.ctr[0]) > self.int_lim - 2.0 or \
                abs(xy[1] - self.ctr[1]) > self.int_lim_y - 0.5   # SEV centre-relative
        n0 = len(self.filter.blacklist)
        # disk: centre + ring so offset-regenerated wall frontiers are skipped too
        rr = max(0.0, self.region_bl_radius - self.filter.blacklist_radius)
        self.filter.add_blacklist(xy)
        if rr > 0:
            for a in np.linspace(0, 2 * np.pi, 8, endpoint=False):
                self.filter.add_blacklist(xy + rr * np.array([np.cos(a), np.sin(a)]))
        if self.current_goal is not None:
            self.filter.add_blacklist(self.current_goal)
        if permanent:
            self.perm_blacklist.extend(np.array(b) for b in self.filter.blacklist[n0:])
            self.get_logger().warn(f'PERMANENT BLACKLIST ({why}) at ({xy[0]:.1f}, {xy[1]:.1f})')
        else:
            self.get_logger().warn(f'TEMP BLACKLIST ({why}) at ({xy[0]:.1f}, {xy[1]:.1f})')
        self.last_failed = xy.copy()
        self.metrics.failed_goals += 1
        self._region_clear(xy)
        self.goal_time = None   # allow immediate re-pick
        self.get_logger().warn(f'BLACKLIST wall/stuck goal ({xy[0]:.2f}, {xy[1]:.2f}) '
                               f'r={self.region_bl_radius:.1f} m: {why}')

    def _stuck_recovery_goal(self, now):
        """SEV 2026-12-02: no progress and within rec_wall of a mapped wall ->
        publish a short goal rec_step straight away from the wall."""
        if self.rec_last is not None and (now - self.rec_last).nanoseconds / 1e9 < self.rec_cool:
            return None
        m = self.map
        k = int(np.ceil(self.rec_wall / m.res))
        r0, c0 = m.world_to_cell(self.pose[0], self.pose[1])
        r0, c0 = int(r0), int(c0)
        rs, re_ = max(0, r0 - k), min(m.n, r0 + k + 1)
        cs, ce = max(0, c0 - k), min(m.n, c0 + k + 1)
        if rs >= re_ or cs >= ce:
            return None
        rr, cc = np.nonzero(m.grid[rs:re_, cs:ce] == 100)
        if rr.size == 0:
            return None
        wx, wy = m.cell_to_world(rr + rs, cc + cs)
        vec = np.stack([self.pose[0] - wx, self.pose[1] - wy], axis=1)
        dist = np.hypot(vec[:, 0], vec[:, 1])
        near = dist <= self.rec_wall
        if not np.any(near):
            return None
        # weight closer wall cells more; result points straight away from the wall
        w = 1.0 / np.maximum(dist[near], 0.05) ** 2
        away = (vec[near] / np.maximum(dist[near], 1e-3)[:, None] * w[:, None]).sum(axis=0)
        n = float(np.hypot(away[0], away[1]))
        if n < 1e-6:
            return None
        away /= n
        goal = self.pose[:2] + self.rec_step * away
        self.get_logger().warn(f'STUCK RECOVERY wall {float(dist[near].min()):.2f} m away -> '
                               f'goal ({goal[0]:.2f}, {goal[1]:.2f}) dir ({away[0]:.2f}, {away[1]:.2f})')
        self.rec_last = now
        return goal

    def _inner_fraction(self):
        m = self.map
        k = int(round((m.half - self.inner_half) / m.res))
        sub = m.grid[k:m.n - k, k:m.n - k]
        return float(np.count_nonzero(sub != -1)) / max(1, sub.size)

    def _escape_if_needed(self, now):
        """Last resort only: escape when the drone is genuinely trapped (touching real wall
        cells AND blocked in most directions). Max `max_escapes` tries, then frontier-only
        mode for `escape_cooldown` s. Target must be free, clear and BFS-reachable."""
        m = self.map
        grid = m.grid
        h, w = grid.shape
        if self.escape_block_until is not None:
            if now < self.escape_block_until:
                return False
            self.escape_block_until = None
            self.escape_count = 0
        r0 = int(np.floor((self.pose[1] - m.origin[1]) / m.res))
        c0 = int(np.floor((self.pose[0] - m.origin[0]) / m.res))
        if not (0 <= r0 < h and 0 <= c0 < w):
            return False
        k = int(np.ceil(self.danger_dist / m.res))
        win = grid[max(0, r0 - k):min(h, r0 + k + 1), max(0, c0 - k):min(w, c0 + k + 1)]
        touching = int((win == 100).sum()) >= self.danger_min_cells
        blocked = 0
        if touching:
            steps = int(np.ceil(self.trap_dist / m.res))
            for dr, dc in ((1,0),(-1,0),(0,1),(0,-1),(1,1),(1,-1),(-1,1),(-1,-1)):
                for s_ in range(1, steps + 1):
                    r, c = r0 + dr * s_, c0 + dc * s_
                    if not (0 <= r < h and 0 <= c < w) or grid[r, c] == 100:
                        blocked += 1
                        break
        trapped = touching and blocked >= self.trap_dirs
        if not trapped:
            if self.escaping:
                self.get_logger().info('Escape done, resuming frontier exploration')
                self.escaping = False
                self.current_goal = None
            self.escape_count = 0
            return False
        if self.escaping and self.goal_time is not None and \
                (now - self.goal_time).nanoseconds / 1e9 < 4.0:
            return True   # give current escape time to work
        if self.escape_count >= self.max_escapes:
            self.get_logger().warn(f'{self.max_escapes} escapes tried; ESCAPE STOPPED, blacklisting trap '
                                   f'region, frontier-only/hover for {self.escape_cooldown:.0f} s')
            self._blacklist_region(self.pose[:2], f'trap: {self.max_escapes} escapes used')
            self.escaping = False
            self.current_goal = None
            self.escape_block_until = now + Duration(seconds=float(self.escape_cooldown))
            return False
        target = self._reachable_safe_cell(r0, c0)
        if target is None:
            self.get_logger().warn('ESCAPE SKIPPED: trapped but no clear/free/non-blacklisted '
                                   'target with line-of-sight; blacklisting trap region, hovering')
            self._blacklist_region(self.pose[:2], 'trap: no safe escape target')
            self.escape_count = 0
            self.current_goal = None
            self.target_goal = None
            self.escape_block_until = now + Duration(seconds=float(self.escape_cooldown))
            self.escaping = False
            return False
        self.escaping = True
        self.escape_count += 1
        self._publish(target, now)
        self.get_logger().warn(f'Trapped ({blocked}/8 dirs blocked) -> escape {self.escape_count}/'
                               f'{self.max_escapes} to {target[0]:.2f}, {target[1]:.2f}')
        return True

    def _reachable_safe_cell(self, r0, c0, max_cells=4000):
        """BFS from the drone over non-occupied cells; return nearest cell that is known free,
        has clearance and is >=0.6 m away. None if none found."""
        from collections import deque
        from .explored.frontier_filter import dilate
        m = self.map
        grid = m.grid
        h, w = grid.shape
        kc = int(np.ceil(self.clearance / m.res))
        safe = (grid == 0) & ~dilate(grid == 100, kc)
        min_c = int(np.ceil(0.6 / m.res))
        seen = np.zeros_like(grid, dtype=bool)
        max_c = int(np.ceil(2.5 / m.res))          # never escape far / behind walls
        near_wall = dilate(grid == 100, max(1, int(np.ceil(0.25 / m.res))))
        def los_ok(r, c):
            k = max(abs(r - r0), abs(c - c0))
            for t in np.linspace(0.0, 1.0, max(2, 2 * k + 1)):
                rr = int(round(r0 + t * (r - r0))); cc = int(round(c0 + t * (c - c0)))
                if grid[rr, cc] == 100 or (t > 0.3 and (near_wall[rr, cc] or grid[rr, cc] != 0)):
                    return False
            return True
        rejected = 0
        q = deque([(r0, c0)]); seen[r0, c0] = True; n = 0
        while q and n < max_cells:
            r, c = q.popleft(); n += 1
            if max(abs(r - r0), abs(c - c0)) > max_c:
                continue
            if safe[r, c] and max(abs(r - r0), abs(c - c0)) >= min_c:
                x, y = m.cell_to_world(r, c)
                if (abs(float(x) - self.ctr[0]) <= self.goal_box and abs(float(y) - self.ctr[1]) <= self.goal_box_y
                        and np.hypot(float(x) - self.ctr[0], float(y) - self.ctr[1]) <= self.goal_rmax
                        and not self.filter.is_blacklisted(float(x), float(y)) and los_ok(r, c)
                        and abs(x) <= self.map.half - 0.5 and abs(y) <= self.map.half - 0.5):
                    return np.array([float(x), float(y)])
                rejected += 1
            for dr, dc in ((1,0),(-1,0),(0,1),(0,-1)):
                rr, cc = r + dr, c + dc
                # only walk known-free cells: unknown pockets may hide wall
                if 0 <= rr < h and 0 <= cc < w and not seen[rr, cc] and \
                        (grid[rr, cc] == 0 or (rr, cc) == (r0, c0)):
                    seen[rr, cc] = True
                    q.append((rr, cc))
        return None

    def _return_and_land(self, now):
        # Hardware: return_home and land_on_complete are separate switches (both default false).
        if (not self.land_on_complete and not self.return_home) or self.land_sent >= 3:
            return
        if self.return_home and not self.land_on_complete and getattr(self, 'home_done', False):
            return
        if self.return_home and self.home is not None:
            d = float(np.linalg.norm(self.pose[:2] - self.home[:2]))
            waited = (now - self.complete_time).nanoseconds / 1e9
            if d > self.reach_dist and waited < self.home_timeout:
                lp = self.home_last_pub
                if lp is None or (now - lp).nanoseconds / 1e9 >= self.home_republish_s:
                    self._publish(self.home[:2], now, force=True)   # periodic re-send keeps traj_server/EGO busy
                    self.home_last_pub = now
                # stall watchdog: no >0.5 m progress in home_stall_s -> re-send; home_max_stalls -> land in place
                ref = getattr(self, 'home_ref', None)
                if ref is None or d < ref[1] - 0.5:
                    self.home_ref = (now, d)
                elif (now - ref[0]).nanoseconds / 1e9 > float(self.get_parameter('home_stall_s').value):
                    self.home_stalls = getattr(self, 'home_stalls', 0) + 1
                    self.home_ref = (now, d)
                    if self.home_stalls >= int(self.get_parameter('home_max_stalls').value):
                        if self.land_on_complete:
                            self.get_logger().warn(f'Return home stalled at {d:.1f} m: landing in place')
                            self.mode_pub.publish(String(data='l'))
                            self.land_sent += 1
                        else:
                            self.get_logger().warn(f'Return home stalled at {d:.1f} m: giving up '
                                                   '(land_on_complete=false: no land command)')
                            self.home_done = True
                        return
                    self.get_logger().warn(f'Return home stalled at {d:.1f} m: re-sending home goal ({self.home_stalls})')
                    self._publish(self.home[:2], now, force=True)
                self.get_logger().info(f'Returning home: {d:.1f} m to go', throttle_duration_sec=3.0)
                return
        if not self.land_on_complete:
            if not getattr(self, 'home_done', False):
                self.get_logger().info('Return home finished (land_on_complete=false: no land command)')
            self.home_done = True
            return
        self.mode_pub.publish(String(data='l'))   # same as mode_key.py 'l' -> bridge land()
        self.land_sent += 1
        self.get_logger().info('At home: land command sent on /mode_key')

    def _force_complete(self, now, why):
        frac = self._inner_fraction()
        self.complete = True
        self.complete_time = now
        self.get_logger().warn(f'Exploration complete ({why}, inner={frac*100:.1f}%) -> home')
        if self.return_home and self.home is not None:
            self._publish(self.home[:2], now, force=True)   # explicitly enabled -> send even in manual mode
            self.home_last_pub = now

    def _publish(self, xy, now, force=False):
        from .explored.frontier import Frontier, ScoredFrontier
        xy = np.array(xy[:2], dtype=float)
        # explore: clamp to interior_limit (brick); home/complete may use goal_box
        lim = min(self.int_lim, self.goal_box) if not self.complete else self.goal_box
        lim_y = min(self.int_lim_y, self.goal_box_y) if not self.complete else self.goal_box_y   # SEV separate y
        cx = float(np.clip(xy[0] - self.ctr[0], -lim, lim) + self.ctr[0])
        cy = float(np.clip(xy[1] - self.ctr[1], -lim_y, lim_y) + self.ctr[1])
        if cx != xy[0] or cy != xy[1]:
            self.get_logger().warn(f'EDGE CLAMP goal ({xy[0]:.2f}, {xy[1]:.2f}) -> ({cx:.2f}, {cy:.2f}) '
                                   f'limit x+-{lim:.1f} y+-{lim_y:.1f} m')
            xy = np.array([cx, cy])
        rmax = min(self.int_lim * 1.35, self.goal_rmax) if not self.complete else min((self.inner_half - 2.0) * 1.2, self.goal_rmax)
        rel = xy - self.ctr
        rr = float(np.hypot(rel[0], rel[1]))
        if rr > rmax:
            self.get_logger().warn(f'EDGE CLAMP corner ({xy[0]:.2f}, {xy[1]:.2f}) r={rr:.1f} -> r={rmax:.1f}')
            xy = self.ctr + rel * (rmax / rr)
        goal = self.selector.select([ScoredFrontier(Frontier(xy, 1), 0.0)], self.flight_z)
        goal.header.stamp = now.to_msg()
        send = self.auto_goals or force
        if send:
            self.goal_pub.publish(goal)
        self.current_goal = np.array(xy[:2], dtype=float)
        self.goal_time = now
        self.goal_start_pose = self.pose[:2].copy()   # SEV: for no-move blacklisting
        self.progress_ref = (now, float(np.linalg.norm(self.pose[:2] - self.current_goal)))
        if send:
            self.sent_goal = self.current_goal.copy()
        return self.current_goal.copy()

    # ---------------- hardware interface ----------------
    def _publish_hardware_outputs(self, now):
        """/frontier/best_goal (preview for RViz and 06_run_demo.sh) and /frontier/status."""
        best = self.best
        if not self.auto_goals:
            xy = getattr(self, 'pending_step', None)
        elif best is not None:
            xy = best.position
        else:
            xy = None
        if xy is not None:
            msg = PoseStamped()
            msg.header.frame_id = self.frame_id
            msg.header.stamp = now.to_msg()
            msg.pose.position.x = float(xy[0])
            msg.pose.position.y = float(xy[1])
            msg.pose.position.z = float(self.flight_z)
            msg.pose.orientation.w = 1.0
            self.best_pub.publish(msg)
        b = f'{xy[0]:.2f},{xy[1]:.2f}' if xy is not None else 'none'
        mode = 'auto' if self.auto_goals else 'manual'
        status = (f'mode={mode} known_m2={self.map.known_area():.1f} '
                  f'explored={self.map.explored_fraction()*100:.1f}% frontiers={len(self.valid)} '
                  f'best={b} failed={self.metrics.failed_goals} complete={self.complete}')
        self.status_pub.publish(String(data=status))

    def go_best_callback(self, request, response):
        """/frontier/go_best: send the current best frontier to EGO, once."""
        now = self.get_clock().now()
        # Old behaviour: if the LAST sent goal was not reached, blacklist it (region) and re-pick.
        if self.sent_goal is not None and self.pose is not None:
            d = float(np.linalg.norm(self.pose[:2] - self.sent_goal))
            if d > self.arrive_dist:
                self._blacklist_region(self.sent_goal,
                                       f'go_best: previous goal not reached ({d:.1f} m away)',
                                       permanent=False)
                self.get_logger().info(f'goal ({self.sent_goal[0]:.2f}, {self.sent_goal[1]:.2f}) not reached, skipping it')
            else:
                self._region_clear(self.sent_goal)
            self.sent_goal = None
            self.current_goal = None
            self.pending_step = None

        step = getattr(self, 'pending_step', None)
        target = getattr(self, 'pending_target', None)
        if step is None and self.best is not None:
            step = np.array(self.best.position[:2], dtype=float)
            target = step
        if step is None:
            response.success = False
            response.message = 'no usable frontier'
            return response
        if target is not None:
            self._region_attempt(target, now)
        self.target_goal = None if target is None else np.array(target[:2], dtype=float)
        sent = self._publish(step, now, force=True)
        self.pending_step = None
        response.success = True
        response.message = f'goal {sent[0]:.2f} {sent[1]:.2f}'
        self.get_logger().info(f'sent frontier goal ({sent[0]:.2f}, {sent[1]:.2f})')
        return response

    def _xyz(self, msg):
        try:
            from sensor_msgs_py import point_cloud2
            arr = point_cloud2.read_points(msg, field_names=('x', 'y', 'z'), skip_nans=True)
            if hasattr(arr, 'dtype') and arr.dtype.names:
                return np.stack([arr['x'], arr['y'], arr['z']], axis=-1).astype(np.float32)
            return np.array([[p[0], p[1], p[2]] for p in arr], dtype=np.float32).reshape(-1, 3)
        except Exception as e:
            self.get_logger().warn(f'PointCloud2 conversion failed: {e}', throttle_duration_sec=5.0)
            return None


def main(args=None):
    rclpy.init(args=args)
    node = ExplorationManager()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
