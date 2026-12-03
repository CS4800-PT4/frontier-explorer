# Frontier detection on the persistent explored grid (free cells bordering unknown)

from collections import deque
from typing import List
import numpy as np
from .frontier import Frontier

N8 = [(-1, -1), (-1, 0), (-1, 1), (0, -1), (0, 1), (1, -1), (1, 0), (1, 1)]


def _shift_any(mask, offsets):
    """OR of mask shifted by offsets (no wraparound)."""
    h, w = mask.shape
    out = np.zeros_like(mask)
    for dr, dc in offsets:
        src = mask[max(0, dr):h + min(0, dr), max(0, dc):w + min(0, dc)]
        out[max(0, -dr):h + min(0, -dr), max(0, -dc):w + min(0, -dc)] |= src
    return out


class FrontierDetector:
    def __init__(self, min_size: int = 8, unknown_radius_cells: int = 5, max_cluster_m: float = 3.0):
        self.min_size = min_size
        self.max_cluster_m = float(max_cluster_m)   # SEV 2026-12-02: split frontier ring into <= this m pieces
        self.unknown_radius = unknown_radius_cells

    def frontier_mask(self, grid):
        free = grid == 0
        unknown = grid == -1
        return free & _shift_any(unknown, [(-1, 0), (1, 0), (0, -1), (0, 1)])

    def detect(self, grid: np.ndarray, origin: np.ndarray, resolution: float,
               current_pose: np.ndarray = None) -> List[Frontier]:
        if grid is None or grid.size == 0:
            return []
        h, w = grid.shape
        fmask = self.frontier_mask(grid)
        visited = np.zeros_like(fmask)
        unknown = (grid == -1).astype(np.int32)
        # integral image for fast unknown counts in a window
        integ = np.pad(unknown, ((1, 0), (1, 0))).cumsum(0).cumsum(1)
        R = self.unknown_radius

        frontiers = []
        fid = 0
        for r0, c0 in zip(*np.nonzero(fmask)):
            if visited[r0, c0]:
                continue
            cells = []
            q = deque([(r0, c0)])
            visited[r0, c0] = True
            while q:
                r, c = q.popleft()
                cells.append((int(r), int(c)))
                for dr, dc in N8:
                    nr, nc = r + dr, c + dc
                    if 0 <= nr < h and 0 <= nc < w and fmask[nr, nc] and not visited[nr, nc]:
                        visited[nr, nc] = True
                        q.append((nr, nc))
            # SEV 2026-12-02: split one big connected ring into tiles of max_cluster_m, then
            # re-connect inside each tile, so far strips become their own goals
            pieces = [cells]
            if self.max_cluster_m > 0:
                kt = max(2, int(round(self.max_cluster_m / resolution)))
                tiles = {}
                for rc in cells:
                    tiles.setdefault((rc[0] // kt, rc[1] // kt), []).append(rc)
                pieces = []
                for tcells in tiles.values():
                    tset = set(tcells); seen = set()
                    for st in tcells:
                        if st in seen:
                            continue
                        comp = []; qq = deque([st]); seen.add(st)
                        while qq:
                            r, c = qq.popleft(); comp.append((r, c))
                            for dr, dc in N8:
                                nb = (r + dr, c + dc)
                                if nb in tset and nb not in seen:
                                    seen.add(nb); qq.append(nb)
                        pieces.append(comp)
            for cells in pieces:
              if len(cells) < self.min_size:
                continue
              arr = np.array(cells)
              cr, cc = arr[:, 0].mean(), arr[:, 1].mean()
              # snap to the frontier cell nearest the centroid (centroid may be in a wall/unknown)
              i = int(np.argmin((arr[:, 0] - cr) ** 2 + (arr[:, 1] - cc) ** 2))
              gr, gc = arr[i]
              r1, r2 = max(0, gr - R), min(h, gr + R + 1)
              c1, c2 = max(0, gc - R), min(w, gc + R + 1)
              unk = int(integ[r2, c2] - integ[r1, c2] - integ[r2, c1] + integ[r1, c1])
              x = origin[0] + (gc + 0.5) * resolution
              y = origin[1] + (gr + 0.5) * resolution
              frontiers.append(Frontier(position=np.array([x, y]), size=len(cells),
                                        unknown_nearby=unk, id=fid, cells=cells,
                                        goal_cell=(int(gr), int(gc))))
              fid += 1
        return frontiers
