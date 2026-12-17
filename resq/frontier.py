"""Frontier detection: free cells that touch unknown space, clustered."""
from __future__ import annotations

from collections import deque
from dataclasses import dataclass
from typing import List, Tuple

import numpy as np

from .grid import FREE, UNKNOWN

Cell = Tuple[int, int]


@dataclass
class Frontier:
    id: int
    cells: List[Cell]          # member cells (ix, iy)
    size: int

    @property
    def centroid(self) -> Tuple[float, float]:
        xs = [c[0] for c in self.cells]
        ys = [c[1] for c in self.cells]
        return float(np.mean(xs)), float(np.mean(ys))


def frontier_mask(view: np.ndarray) -> np.ndarray:
    free = view == FREE
    unk = view == UNKNOWN
    near_unknown = np.zeros_like(free)
    near_unknown[1:, :] |= unk[:-1, :]
    near_unknown[:-1, :] |= unk[1:, :]
    near_unknown[:, 1:] |= unk[:, :-1]
    near_unknown[:, :-1] |= unk[:, 1:]
    return free & near_unknown


def find_frontiers(view: np.ndarray, min_size: int = 5) -> List[Frontier]:
    mask = frontier_mask(view)
    h, w = mask.shape
    seen = np.zeros_like(mask)
    out: List[Frontier] = []
    for y0, x0 in zip(*np.nonzero(mask)):
        if seen[y0, x0]:
            continue
        comp: List[Cell] = []
        dq = deque([(int(x0), int(y0))])
        seen[y0, x0] = True
        while dq:
            x, y = dq.popleft()
            comp.append((x, y))
            for dx in (-1, 0, 1):
                for dy in (-1, 0, 1):
                    nx, ny = x + dx, y + dy
                    if (dx or dy) and 0 <= nx < w and 0 <= ny < h and mask[ny, nx] and not seen[ny, nx]:
                        seen[ny, nx] = True
                        dq.append((nx, ny))
        if len(comp) >= min_size:
            out.append(Frontier(len(out), comp, len(comp)))
    return out
