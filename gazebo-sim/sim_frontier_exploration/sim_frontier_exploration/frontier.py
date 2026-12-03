# data classes

from dataclasses import dataclass, field
from typing import List, Tuple
import numpy as np


@dataclass
class Frontier:
    position: np.ndarray            # goal xy (world, snapped to a free frontier cell)
    size: int
    unknown_nearby: int = 0
    id: int = 0
    cells: List[Tuple[int, int]] = field(default_factory=list)  # (row, col)
    path_len: float = 0.0           # BFS path length from drone (m)
    goal_cell: Tuple[int, int] = (0, 0)
    wall_frac: float = 0.0          # fraction of frontier cells hugging occupied (wall)


@dataclass
class ScoredFrontier:
    frontier: Frontier
    score: float
