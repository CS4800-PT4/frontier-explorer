# Persistent 2D explored map: -1 unknown, 0 free, 100 occupied (world/odom frame)

import numpy as np
from nav_msgs.msg import OccupancyGrid

UNKNOWN, FREE, OCC = -1, 0, 100


class ExploredMap:
    def __init__(self, half_size=20.0, resolution=0.2, z_min=0.2, z_max=2.5,
                 size_x=None, size_y=None):
        self.res = float(resolution)
        # Always square, centred on the odom origin (0, 0): the manager indexes it with one n.
        sx = 2 * float(half_size) if size_x is None else float(size_x)
        sy = 2 * float(half_size) if size_y is None else float(size_y)
        side = max(sx, sy)
        self.size_x = self.size_y = side
        self.half = side / 2.0
        self.n = int(round(side / self.res))
        self.nx = self.ny = self.n
        self.origin = np.array([-self.half, -self.half])
        self.grid = np.full((self.n, self.n), UNKNOWN, dtype=np.int8)
        self.z_min, self.z_max = z_min, z_max
        self.pose = None                      # (x, y, z, yaw), for the hardware visualizer

    # --- coordinate helpers ---
    def world_to_cell(self, x, y):
        c = np.floor((np.asarray(x) - self.origin[0]) / self.res).astype(int)
        r = np.floor((np.asarray(y) - self.origin[1]) / self.res).astype(int)
        return r, c

    def cell_to_world(self, r, c):
        x = self.origin[0] + (np.asarray(c) + 0.5) * self.res
        y = self.origin[1] + (np.asarray(r) + 0.5) * self.res
        return x, y

    def in_bounds(self, r, c):
        return (r >= 0) & (r < self.n) & (c >= 0) & (c < self.n)

    def cell_center(self, r, c):
        return (float(self.origin[0] + (c + 0.5) * self.res),
                float(self.origin[1] + (r + 0.5) * self.res))

    def known_area(self):
        """Explored area (free + occupied) in m^2."""
        return float(np.count_nonzero(self.grid != UNKNOWN)) * self.res * self.res

    # --- updates ---
    def mark_occupied(self, points):
        """points: (N,3) occupied xyz from EGO raw occupancy."""
        if points is None or len(points) == 0:
            return
        m = (points[:, 2] >= self.z_min) & (points[:, 2] <= self.z_max)
        p = points[m]
        if len(p) == 0:
            return
        r, c = self.world_to_cell(p[:, 0], p[:, 1])
        ok = self.in_bounds(r, c)
        self.grid[r[ok], c[ok]] = OCC

    def mark_free(self, x, y, yaw, fov=np.deg2rad(80.0), max_range=4.5,
                  n_rays=61, self_radius=0.6):
        """Ray-cast the camera FOV; cells before the first obstacle become free."""
        # Always clear a small disk around the drone (it is physically there)
        r0, c0 = self.world_to_cell(x, y)
        k = int(np.ceil(self_radius / self.res))
        rr, cc = np.mgrid[-k:k + 1, -k:k + 1]
        disk = rr ** 2 + cc ** 2 <= k * k
        rr, cc = rr[disk] + r0, cc[disk] + c0
        ok = self.in_bounds(rr, cc)
        sub = self.grid[rr[ok], cc[ok]]
        self.grid[rr[ok], cc[ok]] = np.where(sub == OCC, OCC, FREE)

        angles = yaw + np.linspace(-fov / 2, fov / 2, n_rays)
        steps = np.arange(0.0, max_range, self.res * 0.5)
        xs = x + np.outer(np.cos(angles), steps)
        ys = y + np.outer(np.sin(angles), steps)
        r, c = self.world_to_cell(xs, ys)
        inb = self.in_bounds(r, c)
        rc = np.clip(r, 0, self.n - 1)
        ccl = np.clip(c, 0, self.n - 1)
        vals = self.grid[rc, ccl]
        blocked = (vals == OCC) | ~inb
        # index of first blocked sample per ray (len(steps) if none)
        first = np.where(blocked.any(axis=1), blocked.argmax(axis=1), len(steps))
        valid = np.arange(len(steps))[None, :] < first[:, None]
        self.grid[rc[valid], ccl[valid]] = FREE

    # --- stats / msgs ---
    def explored_fraction(self):
        return float(np.count_nonzero(self.grid != UNKNOWN)) / self.grid.size

    def to_msg(self, stamp, frame_id='odom'):
        msg = OccupancyGrid()
        msg.header.stamp = stamp
        msg.header.frame_id = frame_id
        msg.info.resolution = self.res
        msg.info.width = self.n
        msg.info.height = self.n
        msg.info.origin.position.x = float(self.origin[0])
        msg.info.origin.position.y = float(self.origin[1])
        msg.info.origin.orientation.w = 1.0
        msg.data = self.grid.flatten().tolist()
        return msg
