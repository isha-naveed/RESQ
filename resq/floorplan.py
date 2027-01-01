"""ASCII floor plan -> (a) Webots .wbt world, (b) ground-truth grid + victims + spawns (JSON).

One text file is the single source of truth for the simulated building, so the
evaluation (coverage %, localisation error) always matches what Webots shows.

    python -m resq.floorplan floorplans/resq_v0.txt --out worlds/resq_v0.wbt \
        --gt worlds/resq_v0_gt.json --webots-version R2025a
"""
from __future__ import annotations

import argparse
import json
import math
import random
from dataclasses import dataclass
from typing import Dict, List, Tuple

import numpy as np

# ground-truth class codes
FREE, WALL, RUBBLE, DANGER, BASE, CRAWL = 0, 1, 2, 3, 4, 5
CLASS_NAMES = {FREE: "free", WALL: "wall", RUBBLE: "rubble", DANGER: "danger", BASE: "base", CRAWL: "crawl"}
WALL_H = 2.4


@dataclass
class FloorPlan:
    cell: float
    rows: List[str]                   # as in the file, top row = north
    classes: np.ndarray               # [iy, ix], y up
    victims: List[Dict]               # {"id": 1, "x":..., "y":...}
    bases: List[Tuple[float, float]]  # centres of B cells

    @property
    def w(self) -> int:
        return self.classes.shape[1]

    @property
    def h(self) -> int:
        return self.classes.shape[0]

    @property
    def width_m(self) -> float:
        return self.w * self.cell

    @property
    def height_m(self) -> float:
        return self.h * self.cell

    def centre(self, ix: int, iy: int) -> Tuple[float, float]:
        return (ix + 0.5) * self.cell, (iy + 0.5) * self.cell

    # -- ground truth at a finer resolution (for evaluation / offline sim) ------
    def fine(self, res: float = 0.1):
        """Return (ground_occ, wall_occ, free) boolean arrays [iy, ix] at resolution `res`.
        ground_occ = wall|rubble (what a low lidar sees), wall_occ = walls only (high lidar)."""
        k = int(round(self.cell / res))
        up = lambda m: np.kron(m.astype(np.uint8), np.ones((k, k), dtype=np.uint8)).astype(bool)
        wall = up(self.classes == WALL)
        for iy, ix in zip(*np.nonzero(self.classes == CRAWL)):        # side blocks, 0.3 m opening
            wall[iy * k, ix * k:(ix + 1) * k] = True
            wall[(iy + 1) * k - 1, ix * k:(ix + 1) * k] = True
        rub = up(self.classes == RUBBLE)
        return wall | rub, wall, ~(wall | rub)

    def crawl_fine(self, res: float = 0.1) -> np.ndarray:
        k = int(round(self.cell / res))
        return np.kron((self.classes == CRAWL).astype(np.uint8), np.ones((k, k), dtype=np.uint8)).astype(bool)

    def danger_fine(self, res: float = 0.1) -> np.ndarray:
        k = int(round(self.cell / res))
        return np.kron((self.classes == DANGER).astype(np.uint8), np.ones((k, k), dtype=np.uint8)).astype(bool)

    def spawn_points(self, n: int) -> List[Tuple[float, float]]:
        """n well-separated base cells (farthest-point selection)."""
        pts = list(self.bases)
        if not pts:
            raise ValueError("floor plan has no base ('B') cells")
        chosen = [pts[0]]
        while len(chosen) < n and len(chosen) < len(pts):
            best = max(pts, key=lambda p: min((p[0] - c[0]) ** 2 + (p[1] - c[1]) ** 2 for c in chosen))
            chosen.append(best)
        return chosen[:n]

    def ground_truth(self) -> Dict:
        return {
            "cell_size": self.cell, "width_cells": self.w, "height_cells": self.h,
            "width_m": self.width_m, "height_m": self.height_m,
            "legend": CLASS_NAMES, "grid": self.classes.tolist(),   # grid[iy][ix], y up
            "victims": self.victims, "spawns": [{"x": x, "y": y} for x, y in self.spawn_points(3)],
        }


def parse(text: str, cell: float = 0.5) -> FloorPlan:
    rows = [ln.rstrip("\n") for ln in text.splitlines() if ln.strip() and not ln.lstrip().startswith(";")]
    if not rows:
        raise ValueError("empty floor plan")
    width = len(rows[0])
    for i, r in enumerate(rows):
        if len(r) != width:
            raise ValueError(f"row {i} has length {len(r)}, expected {width}")
    h = len(rows)
    classes = np.zeros((h, width), dtype=np.int8)
    victims, bases = [], []
    for r, line in enumerate(rows):
        iy = h - 1 - r
        for ix, ch in enumerate(line):
            if ch == "#":
                classes[iy, ix] = WALL
            elif ch == "R":
                classes[iy, ix] = RUBBLE
            elif ch == "D":
                classes[iy, ix] = DANGER
            elif ch == "B":
                classes[iy, ix] = BASE
                bases.append(((ix + 0.5) * cell, (iy + 0.5) * cell))
            elif ch == "N":
                classes[iy, ix] = CRAWL
            elif ch.isdigit():
                victims.append({"id": int(ch), "x": (ix + 0.5) * cell, "y": (iy + 0.5) * cell})
            elif ch != ".":
                raise ValueError(f"unknown character {ch!r} at row {r}, col {ix}")
    victims.sort(key=lambda v: v["id"])
    bases.sort()
    return FloorPlan(cell, rows, classes, victims, bases)


def load(path: str, cell: float = 0.5) -> FloorPlan:
    with open(path, "r", encoding="utf-8") as f:
        return parse(f.read(), cell)


# ------------------------------------------------------------------- Webots world
def _wall_rects(classes: np.ndarray) -> List[Tuple[int, int, int, int]]:
    """Greedy rectangle cover of wall cells -> (ix0, iy0, nx, ny)."""
    h, w = classes.shape
    wall = classes == WALL
    used = np.zeros_like(wall)
    rects = []
    for iy in range(h):
        for ix in range(w):
            if not wall[iy, ix] or used[iy, ix]:
                continue
            nx = 1
            while ix + nx < w and wall[iy, ix + nx] and not used[iy, ix + nx]:
                nx += 1
            ny = 1
            while iy + ny < h and all(wall[iy + ny, ix + k] and not used[iy + ny, ix + k] for k in range(nx)):
                ny += 1
            used[iy:iy + ny, ix:ix + nx] = True
            rects.append((ix, iy, nx, ny))
    return rects


def _box_solid(name, x, y, z, sx, sy, sz, rgb, rot=(0, 0, 1, 0), roughness=0.95, collide=True):
    bo = f"    boundingObject Box {{ size {sx:.3f} {sy:.3f} {sz:.3f} }}\n" if collide else ""
    return (
        f'Solid {{\n  translation {x:.3f} {y:.3f} {z:.3f}\n'
        f'  rotation {rot[0]:.4f} {rot[1]:.4f} {rot[2]:.4f} {rot[3]:.4f}\n'
        f'  children [\n    Shape {{\n      appearance PBRAppearance {{ baseColor {rgb[0]:.3f} {rgb[1]:.3f} {rgb[2]:.3f} '
        f'roughness {roughness} metalness 0 }}\n      geometry Box {{ size {sx:.3f} {sy:.3f} {sz:.3f} }}\n    }}\n  ]\n'
        f'  name "{name}"\n'
        f'{bo.replace("    boundingObject", "  boundingObject")}}}\n'
    )


def terra_node(x: float, y: float, yaw: float = 0.0, controller: str = "terra_sensor_check",
               n_beams: int = 90, lidar_range: float = 6.0, supervisor: bool = True) -> str:
    """Surveyor SRV-1 (local PROTO) + Lidar/GPS/Compass in its extensionSlot.

    Robot frame (verified in Webots): x forward, y left, z up. The Surveyor is ~0.12 m long, so the
    sensors sit just above its body (top at ~0.07 m, antenna to ~0.082 m). supervisor TRUE is used
    ONLY for ground-truth logging/verification, never for control.
    """
    fov = 6.28318  # must be <= 2*pi (6.2831853) or Webots rejects it
    return (
        f'DEF TERRA SurveyorSrv1 {{\n  translation {x:.3f} {y:.3f} 0\n  rotation 0 0 1 {yaw:.4f}\n'
        f'  name "TERRA"\n  controller "{controller}"\n  supervisor {"TRUE" if supervisor else "FALSE"}\n  extensionSlot [\n'
        f'    GPS {{ translation 0 0 0.09 name "gps" }}\n'
        f'    Compass {{ translation 0 0 0.09 name "compass" }}\n'
        f'    Lidar {{ translation 0 0 0.10 name "lidar" horizontalResolution {n_beams} fieldOfView {fov}\n'
        f'      numberOfLayers 1 minRange 0.05 maxRange {lidar_range:.1f} }}\n'
        f'  ]\n}}\n'
    )


TOP_DOWN_VIEWPOINT = ('Viewpoint {\n  orientation 0.000851875599595093 0.9999992563333879 -0.0008727202493566652 '
                      '1.5432998954065962\n  position 8.51 6.00 34.05\n}\n')


def to_wbt(plan: FloorPlan, version: str = "R2025a", seed: int = 1, fog: bool = True,
           shadows: bool = False, terra: bool = False, controller: str = "terra_sensor_check",
           protos_dir: str = "../protos", supervisor: bool = True) -> str:
    """terra=True adds the Surveyor-based TERRA (with sensors) at the first spawn point."""
    rng = random.Random(seed)
    cs = plan.cell
    out: List[str] = [f"#VRML_SIM {version} utf8\n"]
    if terra:
        out.append(f'EXTERNPROTO "{protos_dir}/SurveyorSrv1.proto"\n')
    cx, cy = plan.width_m / 2, plan.height_m / 2
    viewpoint = (TOP_DOWN_VIEWPOINT if terra else
                 f'Viewpoint {{\n  orientation 1 0 0 0.9\n  position {cx:.2f} {cy - 17:.2f} 14\n}}\n')
    out.append(
        'WorldInfo {\n  title "RESQ - earthquake-damaged building"\n  basicTimeStep 32\n'
        '  coordinateSystem "ENU"\n}\n'
        + viewpoint +
        'Background {\n  skyColor [ 0.03 0.04 0.07 ]\n}\n'
    )
    if fog:
        out.append('Fog {\n  color 0.20 0.17 0.15\n  fogType "EXPONENTIAL"\n  visibilityRange 45\n}\n')
    out.append(
        f'DirectionalLight {{\n  ambientIntensity 0.45\n  direction -0.35 -0.45 -1\n  intensity 0.9\n'
        f'  castShadows {"TRUE" if shadows else "FALSE"}\n}}\n'
    )
    # floor
    out.append(_box_solid("floor", cx, cy, -0.05, plan.width_m, plan.height_m, 0.1, (0.30, 0.30, 0.32), roughness=1.0))

    # walls
    for i, (ix, iy, nx, ny) in enumerate(_wall_rects(plan.classes)):
        x = (ix + nx / 2) * cs
        y = (iy + ny / 2) * cs
        shade = 0.50 + rng.uniform(-0.05, 0.05)
        out.append(_box_solid(f"wall_{i}", x, y, WALL_H / 2, nx * cs, ny * cs, WALL_H, (shade, shade, shade + 0.03)))

    # rubble (static, no physics): a solid mound + random debris on top
    n_r = 0
    for iy in range(plan.h):
        for ix in range(plan.w):
            if plan.classes[iy, ix] != RUBBLE:
                continue
            x0, y0 = plan.centre(ix, iy)
            out.append(_box_solid(f"rubble_{n_r}_base", x0, y0, 0.2, cs * 0.98, cs * 0.98, 0.4, (0.36, 0.30, 0.26)))
            for k in range(rng.randint(3, 5)):
                sx, sy, sz = rng.uniform(0.15, 0.38), rng.uniform(0.15, 0.38), rng.uniform(0.15, 0.40)
                px = x0 + rng.uniform(-cs / 2 + 0.12, cs / 2 - 0.12)
                py = y0 + rng.uniform(-cs / 2 + 0.12, cs / 2 - 0.12)
                ax = (rng.uniform(-1, 1), rng.uniform(-1, 1), 1.5)
                nrm = math.sqrt(sum(a * a for a in ax))
                ang = rng.uniform(0.0, math.pi)
                g = rng.uniform(0.28, 0.5)
                out.append(_box_solid(f"rubble_{n_r}_{k}", px, py, 0.4 + sz / 2 - 0.03, sx, sy, sz,
                                      (g, g * 0.95, g * 0.9), rot=(ax[0] / nrm, ax[1] / nrm, ax[2] / nrm, ang)))
            n_r += 1

    # floor markings: danger zone (red) and deployment base (green) - visual only
    for iy in range(plan.h):
        for ix in range(plan.w):
            c = plan.classes[iy, ix]
            if c in (DANGER, BASE):
                x, y = plan.centre(ix, iy)
                rgb = (0.75, 0.10, 0.08) if c == DANGER else (0.10, 0.55, 0.40)
                out.append(_box_solid(f"mark_{ix}_{iy}", x, y, 0.006, cs * 0.96, cs * 0.96, 0.012, rgb,
                                      roughness=0.8, collide=False))

    # victims: bright orange, no bounding object (camera sees them, lidar does not)
    for v in plan.victims:
        i, x, y = v["id"], v["x"], v["y"]
        out.append(
            f'DEF VICTIM_{i} Solid {{\n  translation {x:.3f} {y:.3f} 0.09\n  children [\n'
            f'    Shape {{ appearance PBRAppearance {{ baseColor 1 0.45 0 roughness 0.6 metalness 0 emissiveColor 0.25 0.08 0 }}\n'
            f'      geometry Box {{ size 0.55 0.22 0.14 }} }}\n'
            f'    Transform {{ translation 0.36 0 0.02 children [ Shape {{ appearance PBRAppearance {{ baseColor 1 0.75 0.55 roughness 0.6 metalness 0 }}\n'
            f'      geometry Sphere {{ radius 0.10 subdivision 2 }} }} ] }}\n'
            f'  ]\n  name "victim_{i}"\n}}\n'
        )

    # a few dim emergency lights above the rooms (cheap: no shadows)
    lights = [(3.5, 8.5), (10.0, 8.5), (16.5, 8.5), (3.5, 3.0), (10.0, 3.0), (16.5, 3.0), (10.0, 6.0)]
    for lx, ly in lights:
        out.append(f'PointLight {{\n  location {lx:.2f} {ly:.2f} 2.1\n  color 1 0.55 0.38\n  intensity 0.7\n'
                   f'  radius 8\n  castShadows FALSE\n}}\n')
    if terra:
        sx, sy = plan.spawn_points(1)[0]
        out.append(terra_node(sx, sy, 0.0, controller, supervisor=supervisor))
    return "\n".join(out)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("plan")
    ap.add_argument("--out", default="worlds/resq_v0.wbt")
    ap.add_argument("--gt", default="worlds/resq_v0_gt.json")
    ap.add_argument("--webots-version", default="R2025a", help="must match your Webots install, e.g. R2025a")
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--no-fog", action="store_true")
    ap.add_argument("--shadows", action="store_true")
    ap.add_argument("--terra", action="store_true", help="add the Surveyor-based TERRA with Lidar/GPS/Compass")
    ap.add_argument("--controller", default="terra_sensor_check", help="controller name for TERRA")
    ap.add_argument("--no-supervisor", action="store_true", help="TERRA without supervisor rights (production)")
    a = ap.parse_args()
    plan = load(a.plan)
    with open(a.out, "w", encoding="utf-8") as f:
        f.write(to_wbt(plan, a.webots_version, a.seed, not a.no_fog, a.shadows, a.terra, a.controller,
                          supervisor=not a.no_supervisor))
    with open(a.gt, "w", encoding="utf-8") as f:
        json.dump(plan.ground_truth(), f)
    print(f"wrote {a.out} and {a.gt}  ({plan.width_m:.0f} m x {plan.height_m:.0f} m, {len(plan.victims)} victims)")


if __name__ == "__main__":
    main()
