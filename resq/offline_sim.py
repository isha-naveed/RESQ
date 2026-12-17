"""Headless kinematic stand-in for Webots.

PURPOSE: sanity-check the brain (mapping, frontier exploration, A*, allocation) on the
floor plan in seconds, and unit-test it. It is NOT the evaluation: the numbers that go
in the report must come from Webots runs. Robots here are perfect point-followers, there
is no physics, collision or sensor noise.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Dict, List, Optional, Sequence, Tuple

import numpy as np

from .allocator import allocate, robot_costmap
from .floorplan import FloorPlan
from .frontier import frontier_mask
from .grid import SharedMap
from .planning import astar, path_blocked, simplify
from .schema import CONFIGS, RobotConfig

RES = 0.1


def raycast(occ: np.ndarray, pose, angles, max_range: float, res: float = RES) -> np.ndarray:
    """Range to first occupied cell along each beam (inf = no return). occ is [iy, ix]."""
    x, y, th = pose
    h, w = occ.shape
    step = res * 0.5
    ds = np.arange(step, max_range + step, step)
    ang = th + np.asarray(angles)
    ix = np.floor((x + np.cos(ang)[:, None] * ds[None, :]) / res).astype(int)
    iy = np.floor((y + np.sin(ang)[:, None] * ds[None, :]) / res).astype(int)
    inb = (ix >= 0) & (ix < w) & (iy >= 0) & (iy < h)
    hit = np.zeros(ix.shape, dtype=bool)
    hit[inb] = occ[iy[inb], ix[inb]]
    hit |= ~inb                      # leaving the map counts as a wall
    first = np.argmax(hit, axis=1)
    any_hit = hit.any(axis=1)
    return np.where(any_hit, ds[first], np.inf)


def visible(occ: np.ndarray, a, b, res: float = RES) -> bool:
    d = math.hypot(b[0] - a[0], b[1] - a[1])
    if d < 1e-6:
        return True
    ang = math.atan2(b[1] - a[1], b[0] - a[0])
    r = raycast(occ, (a[0], a[1], 0.0), [ang], d + 0.3, res)[0]
    return r >= d - 0.25


@dataclass
class SimRobot:
    cfg: RobotConfig
    pos: np.ndarray
    path: List[Tuple[float, float]] = field(default_factory=list)   # world waypoints
    goal: Optional[Tuple[int, int]] = None
    dist: float = 0.0

    @property
    def name(self):
        return self.cfg.name


def run(plan: FloorPlan, names: Sequence[str], t_max: float = 900.0, dt: float = 0.5,
        decide_every: float = 2.0, stop_at_coverage: float = 1.01, verbose: bool = False) -> Dict:
    ground_occ, wall_occ, gt_free = plan.fine(RES)
    h, w = gt_free.shape
    smap = SharedMap(w * RES, h * RES, RES)
    spawns = plan.spawn_points(len(names))
    robots = [SimRobot(CONFIGS[n], np.array(spawns[i], float)) for i, n in enumerate(names)]
    victims = {v["id"]: (v["x"], v["y"]) for v in plan.victims}
    found: Dict[int, Dict] = {}
    curve: List[Tuple[float, float]] = []
    angles = lambda cfg: np.linspace(-math.pi, math.pi, cfg.n_beams, endpoint=False)
    t = 0.0
    next_decide = 0.0
    idle_ticks = 0
    gt_free_n = gt_free.sum()

    def coverage() -> float:
        return float((smap.known_mask() & gt_free).sum() / gt_free_n)

    def scan_all():
        for r in robots:
            occ = wall_occ if r.cfg.kind == "aerial" else ground_occ
            a = angles(r.cfg)
            pose = (float(r.pos[0]), float(r.pos[1]), 0.0)
            rng = raycast(occ, pose, a, r.cfg.lidar_range)
            smap.update(r.cfg.kind, pose, a, rng, r.cfg.lidar_range)
            for vid, vxy in victims.items():
                if vid in found:
                    continue
                if math.hypot(vxy[0] - r.pos[0], vxy[1] - r.pos[1]) <= r.cfg.victim_range and visible(occ, r.pos, vxy):
                    found[vid] = {"t": t, "by": r.name, "xy": vxy}

    while t <= t_max:
        scan_all()
        if t >= next_decide:
            next_decide = t + decide_every
            views = {"ground": smap.ground_view(), "aerial": smap.aerial_view()}
            idle: List[SimRobot] = []
            taken: List[Tuple[int, int]] = []
            for r in robots:
                if r.goal is not None and r.path:
                    view = views[r.cfg.kind]
                    gx, gy = r.goal
                    fm = frontier_mask(view)
                    cell = (int(r.pos[0] / RES), int(r.pos[1] / RES))
                    blk, _ = robot_costmap(view, r.cfg, RES, cell)
                    ok = fm[max(gy - 3, 0):gy + 4, max(gx - 3, 0):gx + 4].any()   # goal still a frontier (nearby)
                    if ok and not path_blocked([cell] + [(int(px / RES), int(py / RES)) for px, py in r.path], blk):
                        taken.append(r.goal)
                        continue
                r.path, r.goal = [], None
                idle.append(r)
            if idle:
                req = [(r.name, r.cfg, (int(r.pos[0] / RES), int(r.pos[1] / RES))) for r in idle]
                assign = allocate(req, views, RES, taken=taken)
                for r in idle:
                    a = assign.get(r.name)
                    if a is None:
                        continue
                    view = views[r.cfg.kind]
                    start = (int(r.pos[0] / RES), int(r.pos[1] / RES))
                    blk, extra = robot_costmap(view, r.cfg, RES, start)
                    cells = astar(blk, start, a.goal, extra)
                    if cells:
                        cells = simplify(cells, blk)
                        r.path = [((cx + 0.5) * RES, (cy + 0.5) * RES) for cx, cy in cells[1:]]
                        r.goal = a.goal
            if all(r.goal is None for r in robots):
                idle_ticks += 1
                if idle_ticks >= 3:
                    break
            else:
                idle_ticks = 0
        # move
        for r in robots:
            budget = r.cfg.max_speed * dt
            while budget > 1e-9 and r.path:
                tx, ty = r.path[0]
                d = math.hypot(tx - r.pos[0], ty - r.pos[1])
                if d <= budget:
                    r.pos[:] = (tx, ty)
                    r.dist += d
                    budget -= d
                    r.path.pop(0)
                else:
                    r.pos += np.array([tx - r.pos[0], ty - r.pos[1]]) * (budget / d)
                    r.dist += budget
                    budget = 0.0
        if int(round(t / dt)) % 10 == 0:
            curve.append((t, coverage()))
        if coverage() >= stop_at_coverage:
            break
        t += dt
    curve.append((t, coverage()))
    return {"names": list(names), "time": t, "coverage": coverage(), "curve": curve, "found": found,
            "dist": {r.name: round(r.dist, 1) for r in robots}, "map": smap, "robots": robots}
