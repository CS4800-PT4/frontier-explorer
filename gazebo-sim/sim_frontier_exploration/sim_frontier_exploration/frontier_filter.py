# Removes frontiers that are too small, near the map edge, too close to obstacles,
# unreachable (BFS over known-free space), or blacklisted. Stores path_len.

from collections import deque
from typing import List
import numpy as np
from .frontier import Frontier

N8 = [(-1, -1, 1.4142), (-1, 0, 1.0), (-1, 1, 1.4142), (0, -1, 1.0),
      (0, 1, 1.0), (1, -1, 1.4142), (1, 0, 1.0), (1, 1, 1.4142)]


def dilate(mask, k):
    """Square-ish disk dilation by k cells using shifts (numpy only)."""
    h, w = mask.shape
    out = mask.copy()
    for dr in range(-k, k + 1):
        for dc in range(-k, k + 1):
            if dr * dr + dc * dc > k * k or (dr == 0 and dc == 0):
                continue
            src = mask[max(0, dr):h + min(0, dr), max(0, dc):w + min(0, dc)]
            out[max(0, -dr):h + min(0, -dr), max(0, -dc):w + min(0, -dc)] |= src
    return out


class FrontierFilter:
    def __init__(self, min_size: int = 8, min_clearance: float = 0.7,
                 map_half: float = 20.0, edge_margin: float = 2.0,
                 blacklist_radius: float = 1.0, snap_radius: float = 1.2):
        self.min_size = min_size
        self.min_clearance = min_clearance
        self.map_half = map_half
        self.edge_margin = edge_margin
        self.blacklist_radius = blacklist_radius
        self.snap_radius = snap_radius
        self.wall_avoid = 1.3        # snap prefers cells farther than this from occupied
        self.snap_wall_pen = 4.0     # m^2-equivalent penalty for snapping inside wall band
        self.snap_center_w = 0.3     # per m from origin
        self.blacklist = []          # list of np.array([x, y])
        self.last_dist = None        # BFS distance field (cells*res), for debugging

    def add_blacklist(self, xy):
        self.blacklist.append(np.array(xy[:2], dtype=float))

    def _bfs(self, passable, start):
        h, w = passable.shape
        dist = np.full((h, w), np.inf)
        sr, sc = start
        if not (0 <= sr < h and 0 <= sc < w):
            return dist
        dist[sr, sc] = 0.0
        q = deque([(sr, sc)])
        # simple BFS-ish relaxation (Dijkstra-light; good enough on a 200x200 grid)
        while q:
            r, c = q.popleft()
            d0 = dist[r, c]
            for dr, dc, cost in N8:
                nr, nc = r + dr, c + dc
                if 0 <= nr < h and 0 <= nc < w and passable[nr, nc]:
                    nd = d0 + cost
                    if nd < dist[nr, nc] - 1e-6:
                        dist[nr, nc] = nd
                        q.append((nr, nc))
        return dist

    def filter(self, frontiers: List[Frontier], grid: np.ndarray,
               origin: np.ndarray, resolution: float,
               current_pose: np.ndarray, avoid=None, avoid_radius: float = 0.0) -> List[Frontier]:
        if not frontiers:
            return []
        h, w = grid.shape
        k = int(np.ceil(self.min_clearance / resolution))
        blocked = dilate(grid == 100, k)
        passable = (grid == 0) & ~blocked
        sr = int(np.floor((current_pose[1] - origin[1]) / resolution))
        sc = int(np.floor((current_pose[0] - origin[0]) / resolution))
        # let the start cell and a small disk around the drone be passable
        ks = k + 1   # drone may sit inside the clearance band; let it plan out
        rr, cc = np.mgrid[-ks:ks + 1, -ks:ks + 1]
        rr, cc = np.clip(rr + sr, 0, h - 1), np.clip(cc + sc, 0, w - 1)
        passable[rr, cc] |= (grid[rr, cc] != 100)
        self.last_blocked = blocked
        dist = self._bfs(passable, (sr, sc))
        self.last_dist = dist

        lim = self.map_half - self.edge_margin
        # reachable cells that satisfy clearance (goal candidates): never inside inflate/walls
        reach = np.isfinite(dist) & passable
        snap_k = max(1, int(np.ceil(self.snap_radius / resolution)))
        occ = grid == 100
        wall_near = dilate(occ, max(1, int(np.ceil(0.6 / resolution))))     # frontier touches wall
        wall_band = dilate(occ, max(1, int(np.ceil(self.wall_avoid / resolution))))  # snap avoids
        valid = []
        for f in frontiers:
            if f.size < self.min_size:
                continue
            arr = np.array(f.cells)
            gr, gc = f.goal_cell
            # candidate goal: reachable, clear cell within snap_radius of the frontier
            # (pulled back from the free/unknown edge so we never park on a hidden wall)
            r1, r2 = max(0, gr - snap_k), min(h, gr + snap_k + 1)
            c1, c2 = max(0, gc - snap_k), min(w, gc + snap_k + 1)
            sub = reach[r1:r2, c1:c2]
            if not sub.any():
                # try other frontier cells of the cluster
                d = dist[arr[:, 0], arr[:, 1]]
                ok = np.isfinite(d) & passable[arr[:, 0], arr[:, 1]]
                if not ok.any():
                    continue
                a = arr[ok]
                i = int(np.argmin((a[:, 0] - gr) ** 2 + (a[:, 1] - gc) ** 2))
                r, c = int(a[i, 0]), int(a[i, 1])
            else:
                rs, cs = np.nonzero(sub)
                rs, cs = rs + r1, cs + c1
                # snap INWARD: penalise cells in the wall band, reward moving toward centre
                cx = origin[0] + (cs + 0.5) * resolution
                cy = origin[1] + (rs + 0.5) * resolution
                cost = ((rs - gr) ** 2 + (cs - gc) ** 2) * resolution ** 2 \
                    + self.snap_wall_pen * wall_band[rs, cs] \
                    + self.snap_center_w * np.hypot(cx, cy)
                i = int(np.argmin(cost))
                r, c = int(rs[i]), int(cs[i])
            x = origin[0] + (c + 0.5) * resolution
            y = origin[1] + (r + 0.5) * resolution
            # frontier itself AND goal must be well inside the map (no rim frontiers)
            fx = origin[0] + (gc + 0.5) * resolution
            fy = origin[1] + (gr + 0.5) * resolution
            # square edge AND rounded corners: corners of the square sit past the walls
            if max(abs(x), abs(y), abs(fx), abs(fy)) > lim - 0.5 or \
                    max(np.hypot(x, y), np.hypot(fx, fy)) > (lim - 2.0) * 1.2:
                continue
            if self.is_blacklisted(x, y) or self.is_blacklisted(fx, fy):
                continue
            if blocked[r, c] or grid[r, c] != 0:
                continue
            if avoid is not None and np.hypot(x - avoid[0], y - avoid[1]) < avoid_radius:
                continue
            f.position = np.array([x, y])
            f.goal_cell = (r, c)
            f.path_len = float(dist[r, c] * resolution)
            f.wall_frac = float(wall_near[arr[:, 0], arr[:, 1]].mean())
            valid.append(f)
        return valid

    def is_blacklisted(self, x, y):
        return any(np.hypot(x - b[0], y - b[1]) < self.blacklist_radius for b in self.blacklist)

    def step_toward(self, goal_cell, max_step, origin, resolution):
        """Walk back along the BFS distance field from goal_cell toward the drone until the
        path distance is <= max_step. Every cell on this walk is clear+reachable."""
        dist = self.last_dist
        if dist is None:
            return None
        h, w = dist.shape
        r, c = goal_cell
        lim = max_step / resolution
        for _ in range(h * w):
            if dist[r, c] <= lim:
                break
            best = (dist[r, c], r, c)
            for dr, dc, _cst in N8:
                nr, nc = r + dr, c + dc
                if 0 <= nr < h and 0 <= nc < w and dist[nr, nc] < best[0]:
                    best = (dist[nr, nc], nr, nc)
            if best[1] == r and best[2] == c:
                break
            r, c = best[1], best[2]
        return np.array([origin[0] + (c + 0.5) * resolution, origin[1] + (r + 0.5) * resolution])
