"""Occupancy grid (log-odds) and the two-layer shared map.

Convention everywhere: arrays are indexed [iy, ix], world x -> ix, world y -> iy,
y points "up" (north). Cell (ix, iy) covers [ox + ix*res, ox + (ix+1)*res).
"""
from __future__ import annotations

import numpy as np

UNKNOWN, FREE, OCC, AERIAL_FREE = -1, 0, 1, 2


class OccupancyGrid:
    def __init__(self, width_m: float, height_m: float, res: float = 0.1,
                 origin=(0.0, 0.0), l_occ: float = 0.9, l_free: float = -0.5, clip: float = 4.0):
        self.res = res
        self.w = int(round(width_m / res))
        self.h = int(round(height_m / res))
        self.ox, self.oy = origin
        self.l_occ, self.l_free, self.clip = l_occ, l_free, clip
        self.logodds = np.zeros((self.h, self.w), dtype=np.float32)
        self.touched = np.zeros((self.h, self.w), dtype=bool)

    # -- coordinates ---------------------------------------------------------
    def world_to_cell(self, x: float, y: float):
        return int(np.floor((x - self.ox) / self.res)), int(np.floor((y - self.oy) / self.res))

    def cell_to_world(self, ix: int, iy: int):
        return self.ox + (ix + 0.5) * self.res, self.oy + (iy + 0.5) * self.res

    def in_bounds(self, ix: int, iy: int) -> bool:
        return 0 <= ix < self.w and 0 <= iy < self.h

    # -- sensor update -------------------------------------------------------
    def update_scan(self, pose, angles, ranges, max_range: float) -> None:
        """Fuse one lidar sweep. pose=(x, y, theta); angles relative to heading.
        A range that is inf/nan/>=max_range means 'no return' (free space only)."""
        x, y, th = pose
        angles = np.asarray(angles, dtype=float)
        ranges = np.asarray(ranges, dtype=float)
        hit = np.isfinite(ranges) & (ranges < max_range * 0.999)
        r_eff = np.where(hit, ranges, max_range)
        step = self.res * 0.5
        ds = np.arange(0.0, max_range + step, step)
        ang = th + angles
        px = x + np.cos(ang)[:, None] * ds[None, :]
        py = y + np.sin(ang)[:, None] * ds[None, :]
        lim = (r_eff - np.where(hit, self.res * 0.75, 0.0))[:, None]
        ix = np.floor((px - self.ox) / self.res).astype(np.int64)
        iy = np.floor((py - self.oy) / self.res).astype(np.int64)
        inb = (ds[None, :] < lim) & (ix >= 0) & (ix < self.w) & (iy >= 0) & (iy < self.h)
        if inb.any():
            flat = np.unique(iy[inb] * self.w + ix[inb])
            fy, fx = np.divmod(flat, self.w)
            self.logodds[fy, fx] += self.l_free
            self.touched[fy, fx] = True
        if hit.any():
            ex = x + ranges[hit] * np.cos(ang[hit])
            ey = y + ranges[hit] * np.sin(ang[hit])
            hx = np.floor((ex - self.ox) / self.res).astype(np.int64)
            hy = np.floor((ey - self.oy) / self.res).astype(np.int64)
            ok = (hx >= 0) & (hx < self.w) & (hy >= 0) & (hy < self.h)
            if ok.any():
                flat = np.unique(hy[ok] * self.w + hx[ok])
                oy_, ox_ = np.divmod(flat, self.w)
                self.logodds[oy_, ox_] += self.l_occ
                self.touched[oy_, ox_] = True
        np.clip(self.logodds, -self.clip, self.clip, out=self.logodds)

    # -- views ---------------------------------------------------------------
    def state(self) -> np.ndarray:
        """int8 array: UNKNOWN(-1), FREE(0), OCC(1)."""
        s = np.where(self.logodds > 0.0, OCC, FREE).astype(np.int8)
        s[~self.touched] = UNKNOWN
        return s

    def known_fraction(self) -> float:
        return float(self.touched.mean())


class SharedMap:
    """Two layers fused into one picture.

    ground : updated by TERRA / SERPENT (lidar at low height -> sees rubble + walls)
    aerial : updated by AERO (lidar above rubble height -> sees walls only)

    Aerial *occupied* cells are real obstacles for everybody. Aerial *free* cells
    never override the ground layer (the drone flies over rubble, so its free
    space is not proof that a ground robot can pass).
    """

    def __init__(self, width_m: float, height_m: float, res: float = 0.1, origin=(0.0, 0.0)):
        self.res = res
        self.ground = OccupancyGrid(width_m, height_m, res, origin)
        self.aerial = OccupancyGrid(width_m, height_m, res, origin)

    def update(self, kind: str, pose, angles, ranges, max_range: float) -> None:
        (self.aerial if kind == "aerial" else self.ground).update_scan(pose, angles, ranges, max_range)

    def ground_view(self) -> np.ndarray:
        g = self.ground.state()
        a = self.aerial.state()
        g[a == OCC] = OCC
        return g

    def aerial_view(self) -> np.ndarray:
        return self.aerial.state()

    def display_view(self) -> np.ndarray:
        """For the dashboard: UNKNOWN / FREE (ground verified) / OCC / AERIAL_FREE."""
        g = self.ground_view()
        a = self.aerial.state()
        out = g.copy()
        out[(g == UNKNOWN) & (a == FREE)] = AERIAL_FREE
        return out

    def known_mask(self) -> np.ndarray:
        return self.ground.touched | self.aerial.touched
