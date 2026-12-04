from typing import List, Optional
import numpy as np
from .frontier import Frontier, ScoredFrontier


class FrontierRanker:
    """score = info*unknown_nearby - dist*path_len - turn*|dyaw| (+ hysteresis bonus)."""

    def __init__(self, info_weight: float = 1.0, dist_weight: float = 2.0,
                 turn_weight: float = 0.5, hysteresis: float = 5.0,
                 hysteresis_radius: float = 1.0,
                 center_weight: float = 0.5, center=(0.0, 0.0), wall_weight: float = 0.0,
                 perim_start: float = 9.0, perim_weight: float = 6.0):
        self.info_weight = info_weight
        self.dist_weight = dist_weight
        self.turn_weight = turn_weight
        self.hysteresis = hysteresis
        self.hysteresis_radius = hysteresis_radius
        self.center_weight = center_weight
        self.center = np.asarray(center, dtype=float)
        self.wall_weight = wall_weight
        self.perim_start = float(perim_start)
        self.perim_weight = float(perim_weight)

    def rank(self, frontiers: List[Frontier], current_pose: np.ndarray,
             yaw: float = 0.0, current_goal: Optional[np.ndarray] = None) -> List[ScoredFrontier]:
        scored = []
        for f in frontiers:
            v = f.position - current_pose[:2]
            dyaw = abs(np.arctan2(np.sin(np.arctan2(v[1], v[0]) - yaw),
                                  np.cos(np.arctan2(v[1], v[0]) - yaw)))
            path = f.path_len if f.path_len > 0 else float(np.linalg.norm(v))
            score = (self.info_weight * f.unknown_nearby
                     - self.dist_weight * path
                     - self.turn_weight * dyaw
                     - self.center_weight * float(np.linalg.norm(f.position - self.center))
                     - self._wall_pen(f))
            if current_goal is not None and \
                    np.linalg.norm(f.position - current_goal[:2]) < self.hysteresis_radius:
                score += self.hysteresis
            scored.append(ScoredFrontier(frontier=f, score=float(score)))
        scored.sort(key=lambda s: s.score, reverse=True)
        return scored

    # perimeter walls lose hard; interior shelves (free both sides) only lightly penalised
    # (perim_start / perim_weight are constructor args; hardware sets perim_weight 0)
    def _wall_pen(self, f):
        wf = float(getattr(f, 'wall_frac', 0.0))
        edge = max(abs(float(f.position[0])), abs(float(f.position[1])))
        over = max(0.0, edge - self.perim_start)
        perim = min(1.0, over / 3.0)          # 0 interior .. 1 at >=12 m
        w = self.wall_weight * (0.35 + 0.65 * perim) * (1.0 + 2.0 * perim)
        return w * wf + self.perim_weight * over * (1.0 + wf)
