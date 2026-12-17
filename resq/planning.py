"""Grid planning: obstacle inflation, A*, Dijkstra cost fields, path simplification."""
from __future__ import annotations

import heapq
import math
from typing import List, Optional, Tuple

import numpy as np

Cell = Tuple[int, int]  # (ix, iy)
SQ2 = math.sqrt(2.0)
_NEIGH = [(1, 0, 1.0), (-1, 0, 1.0), (0, 1, 1.0), (0, -1, 1.0),
          (1, 1, SQ2), (1, -1, SQ2), (-1, 1, SQ2), (-1, -1, SQ2)]


def inflate(blocked: np.ndarray, radius_cells: float) -> np.ndarray:
    """Grow True cells by a disc of radius_cells (robot footprint)."""
    out = blocked.copy()
    if radius_cells <= 0:
        return out
    h, w = blocked.shape
    r = int(math.ceil(radius_cells))
    r2 = radius_cells * radius_cells + 1e-9
    for dy in range(-r, r + 1):
        for dx in range(-r, r + 1):
            if (dx or dy) and dx * dx + dy * dy <= r2:
                dst_y = slice(max(dy, 0), h + min(dy, 0))
                src_y = slice(max(-dy, 0), h + min(-dy, 0))
                dst_x = slice(max(dx, 0), w + min(dx, 0))
                src_x = slice(max(-dx, 0), w + min(-dx, 0))
                out[dst_y, dst_x] |= blocked[src_y, src_x]
    return out


def _octile(dx: int, dy: int) -> float:
    dx, dy = abs(dx), abs(dy)
    return (dx + dy) + (SQ2 - 2.0) * min(dx, dy)


def _step_ok(blocked, x, y, dx, dy, w, h) -> bool:
    nx, ny = x + dx, y + dy
    if not (0 <= nx < w and 0 <= ny < h) or blocked[ny, nx]:
        return False
    if dx and dy and (blocked[y, nx] or blocked[ny, x]):  # no corner cutting
        return False
    return True


def astar(blocked: np.ndarray, start: Cell, goal: Cell,
          extra_cost: Optional[np.ndarray] = None) -> Optional[List[Cell]]:
    """8-connected A*. The start cell is always allowed (robot may sit in an
    inflated zone). Returns list of cells start..goal or None."""
    h, w = blocked.shape
    sx, sy = start
    gx, gy = goal
    if not (0 <= gx < w and 0 <= gy < h) or blocked[gy, gx]:
        return None
    if start == goal:
        return [start]
    g = {start: 0.0}
    came = {}
    pq = [(_octile(gx - sx, gy - sy), 0, sx, sy)]
    closed = set()
    n = 0
    while pq:
        _, _, x, y = heapq.heappop(pq)
        if (x, y) in closed:
            continue
        if (x, y) == (gx, gy):
            path = [(x, y)]
            while path[-1] in came:
                path.append(came[path[-1]])
            return path[::-1]
        closed.add((x, y))
        gc = g[(x, y)]
        for dx, dy, c in _NEIGH:
            if not _step_ok(blocked, x, y, dx, dy, w, h):
                continue
            nx, ny = x + dx, y + dy
            ng = gc + c + (float(extra_cost[ny, nx]) if extra_cost is not None else 0.0)
            if ng < g.get((nx, ny), 1e18):
                g[(nx, ny)] = ng
                came[(nx, ny)] = (x, y)
                n += 1
                heapq.heappush(pq, (ng + _octile(gx - nx, gy - ny), n, nx, ny))
    return None


def dijkstra_costs(blocked: np.ndarray, start: Cell,
                   extra_cost: Optional[np.ndarray] = None) -> np.ndarray:
    """Cost-to-reach every cell (in cell units) from start; inf where unreachable."""
    h, w = blocked.shape
    dist = np.full((h, w), np.inf)
    sx, sy = start
    if not (0 <= sx < w and 0 <= sy < h):
        return dist
    dist[sy, sx] = 0.0
    pq = [(0.0, sx, sy)]
    while pq:
        d, x, y = heapq.heappop(pq)
        if d > dist[y, x]:
            continue
        for dx, dy, c in _NEIGH:
            if not _step_ok(blocked, x, y, dx, dy, w, h):
                continue
            nx, ny = x + dx, y + dy
            nd = d + c + (float(extra_cost[ny, nx]) if extra_cost is not None else 0.0)
            if nd < dist[ny, nx]:
                dist[ny, nx] = nd
                heapq.heappush(pq, (nd, nx, ny))
    return dist


def line_cells(a: Cell, b: Cell) -> List[Cell]:
    """Bresenham line, inclusive."""
    x0, y0 = a
    x1, y1 = b
    dx, dy = abs(x1 - x0), abs(y1 - y0)
    sx = 1 if x0 < x1 else -1
    sy = 1 if y0 < y1 else -1
    err = dx - dy
    cells = []
    while True:
        cells.append((x0, y0))
        if (x0, y0) == (x1, y1):
            return cells
        e2 = 2 * err
        if e2 > -dy:
            err -= dy
            x0 += sx
        if e2 < dx:
            err += dx
            y0 += sy


def line_of_sight(blocked: np.ndarray, a: Cell, b: Cell) -> bool:
    return not any(blocked[y, x] for x, y in line_cells(a, b)[1:])


def simplify(path: List[Cell], blocked: np.ndarray) -> List[Cell]:
    """Drop waypoints that are redundant under straight-line visibility."""
    if len(path) <= 2:
        return list(path)
    out = [path[0]]
    i = 0
    while i < len(path) - 1:
        j = len(path) - 1
        while j > i + 1 and not line_of_sight(blocked, path[i], path[j]):
            j -= 1
        out.append(path[j])
        i = j
    return out


def path_blocked(path: List[Cell], blocked: np.ndarray, lookahead: int = 60) -> bool:
    """True if any of the next `lookahead` cells of an active path became blocked."""
    h, w = blocked.shape
    for x, y in path[1:lookahead]:
        if not (0 <= x < w and 0 <= y < h) or blocked[y, x]:
            return True
    return False
