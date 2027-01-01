"""Greedy utility-based task allocation with per-robot capability (cost maps).

utility = alpha * information_gain(frontier size) - beta * travel_cost(metres)

Each robot gets its OWN blocked map (footprint inflation), so SERPENT (small)
reaches frontiers behind narrow gaps that TERRA (large) cannot; a frontier that
a robot cannot reach is simply not a candidate for it.
"""
from __future__ import annotations

from dataclasses import dataclass
from typing import Dict, Iterable, List, Optional, Sequence, Tuple

import math

import numpy as np

from .frontier import Frontier, find_frontiers
from .grid import OCC, UNKNOWN
from .planning import dijkstra_costs, inflate
from .schema import RobotConfig

Cell = Tuple[int, int]


@dataclass
class Assignment:
    robot: str
    goal: Cell
    cost_m: float
    score: float
    frontier_size: int


def robot_costmap(view: np.ndarray, cfg: RobotConfig, res: float, start: Optional[Cell] = None,
                  hazard: Optional[np.ndarray] = None, hazard_cost: float = 8.0,
                  unknown_cost: float = 2.0, clearance_m: float = 0.0,
                  clearance_cost: float = 2.0) -> Tuple[np.ndarray, np.ndarray]:
    """(blocked, extra_cost) for one robot.

    * blocked : occupied cells inflated by the robot's footprint (SERPENT small, TERRA big)
    * extra   : unknown space is passable but costs more (optimistic planning: we re-plan as
                walls appear); hazard zones cost a lot for ground robots (AERO flies over).
    * around `start` the inflation is lifted (only truly occupied cells stay blocked) so a robot
      that finds a wall right next to it can always plan its way out.
    * clearance_m > 0 adds a soft cost band (not a hard block) this far beyond the footprint so
      planned paths keep away from walls/door jambs instead of grazing them (default 0 = off).
    """
    blocked = inflate(view == OCC, cfg.radius_m / res)
    if start is not None:
        r = int(math.ceil(cfg.radius_m / res)) + 1
        x, y = start
        ys = slice(max(y - r, 0), y + r + 1)
        xs = slice(max(x - r, 0), x + r + 1)
        blocked[ys, xs] = view[ys, xs] == OCC
    extra = (view == UNKNOWN).astype(float) * unknown_cost
    if clearance_m > 0:
        soft = inflate(view == OCC, (cfg.radius_m + clearance_m) / res) & ~blocked
        extra = extra + soft.astype(float) * clearance_cost
    if hazard is not None and cfg.kind == "ground":
        extra = extra + hazard.astype(float) * hazard_cost
    return blocked, extra


def allocate(robots: Sequence[Tuple[str, RobotConfig, Cell]],
             views: Dict[str, np.ndarray], res: float,
             taken: Iterable[Cell] = (), min_sep_m: float = 1.5,
             alpha: float = 1.0, beta: float = 1.0, min_frontier: int = 5,
             hazard: Optional[np.ndarray] = None, hazard_cost: float = 8.0
             ) -> Dict[str, Assignment]:
    """Greedy sequential assignment of frontiers to (idle) robots.

    robots : (name, config, current cell)
    views  : {"ground": state array, "aerial": state array}
    taken  : goals of robots that are already busy (keeps robots spread out)
    """
    frontiers: Dict[str, List[Frontier]] = {k: find_frontiers(v, min_frontier) for k, v in views.items()}
    pairs: List[Tuple[float, str, Cell, float, int]] = []
    for name, cfg, cell in robots:
        view = views[cfg.kind]
        blocked, extra = robot_costmap(view, cfg, res, cell, hazard, hazard_cost)
        dist = dijkstra_costs(blocked, cell, extra)
        for f in frontiers[cfg.kind]:
            xs = np.array([c[0] for c in f.cells])
            ys = np.array([c[1] for c in f.cells])
            d = dist[ys, xs]
            k = int(np.argmin(d))
            if not np.isfinite(d[k]):
                continue
            cost_m = float(d[k]) * res
            if cost_m < 0.3:          # robot is already standing on this frontier
                continue
            score = alpha * min(f.size, 40) * res - beta * cost_m
            pairs.append((score, name, (int(xs[k]), int(ys[k])), cost_m, f.size))

    pairs.sort(key=lambda p: -p[0])
    chosen: Dict[str, Assignment] = {}
    goals = list(taken)
    sep = min_sep_m / res
    for score, name, goal, cost_m, size in pairs:
        if name in chosen:
            continue
        if any((goal[0] - g[0]) ** 2 + (goal[1] - g[1]) ** 2 < sep * sep for g in goals):
            continue
        chosen[name] = Assignment(name, goal, cost_m, score, size)
        goals.append(goal)
    return chosen
