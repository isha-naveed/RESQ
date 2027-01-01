"""worlds/resq_city.wbt: visual upgrade of resq_demo.wbt (same plan, robots, devices and mission).

    python -m resq.build_city

Rule used everywhere: the LiDAR renders visual geometry at about 0.07-0.12 m, so anything inside the
building at that height is a REAL obstacle with a bounding box. Decoration is either outside the
outer walls, flat on the floor, or above LiDAR height.
"""
from __future__ import annotations

import math
import random
import re

from .build_demo import build as build_demo
from .floorplan import CRAWL, DANGER, FREE, WALL, load

PLAN, OUT = "floorplans/resq_demo.txt", "worlds/resq_city.wbt"
LOW_H, TALL_H = 1.0, 2.4


def mat(rgb=(1, 1, 1), tex=None, scale=(1, 1), rough=0.8, metal=0.0, glow=None, alpha=0.0):
    s = "PBRAppearance { baseColor %.2f %.2f %.2f roughness %.2f metalness %.2f " % (*rgb, rough, metal)
    if tex:
        s += 'baseColorMap ImageTexture { url "textures/%s.png" } textureTransform TextureTransform { scale %.2f %.2f } ' % (tex, *scale)
    if glow:
        s += "emissiveColor %.2f %.2f %.2f " % glow
    if alpha:
        s += "transparency %.2f " % alpha
    return s + "}"


def shape(geom, material, at=(0, 0, 0), rot=None):
    r = "rotation %.3f %.3f %.3f %.3f " % rot if rot else ""
    return "Pose { translation %.3f %.3f %.3f %schildren [ Shape { appearance %s geometry %s } ] }\n" % (*at, r, material, geom)


def box(size, material, at, rot=None):
    return shape("Box { size %.3f %.3f %.3f }" % size, material, at, rot)


def cyl(r, h, material, at, rot=None):
    return shape("Cylinder { radius %.3f height %.3f }" % (r, h), material, at, rot)


def ball(r, material, at):
    return shape("Sphere { radius %.3f subdivision 2 }" % r, material, at)


def capsule(r, h, material, at, rot=(0, 1, 0, 1.5708)):
    return shape("Capsule { radius %.3f height %.3f }" % (r, h), material, at, rot)


def group(parts):
    return "Group { children [\n%s] }\n" % "".join(parts)


# ------------------------------------------------------------------ victims
def victim(i, x, y):
    skin, hair = mat((0.86, 0.62, 0.48)), mat((0.08, 0.05, 0.03))
    shirt = mat([(0.85, 0.12, 0.10), (0.10, 0.35, 0.80), (0.95, 0.65, 0.05), (0.15, 0.55, 0.25)][(i - 1) % 4])
    pants, shoe = mat((0.12, 0.15, 0.28)), mat((0.05, 0.05, 0.05))
    p = [capsule(0.085, 0.17, shirt, (0.05, 0, 0.09)),
         ball(0.072, skin, (0.27, 0, 0.09)), ball(0.070, hair, (0.295, 0, 0.11)),
         capsule(0.030, 0.20, shirt, (0.07, 0.14, 0.04), (0.45, 1, 0, 1.62)),
         capsule(0.030, 0.20, shirt, (0.11, -0.13, 0.04), (-0.55, 1, 0, 1.62)),
         ball(0.030, skin, (-0.04, 0.19, 0.04)), ball(0.030, skin, (0.24, -0.18, 0.04)),
         capsule(0.042, 0.24, pants, (-0.20, 0.055, 0.05)), capsule(0.042, 0.24, pants, (-0.19, -0.065, 0.05), (-0.18, 1, 0, 1.59)),
         box((0.05, 0.07, 0.09), shoe, (-0.36, 0.06, 0.05)), box((0.05, 0.07, 0.09), shoe, (-0.35, -0.095, 0.05)),
         # dust sheet of debris over one leg, above the body (visual only)
         box((0.20, 0.34, 0.035), mat(tex="concrete"), (-0.19, 0.03, 0.135), (1, 0.3, 0, 0.22))]
    return ('DEF VICTIM_%d Solid { translation %.3f %.3f 0 children [\n%s]\n  name "victim_%d" model "victim"\n'
            '  recognitionColors [ 1 0.45 0 ] }\n' % (i, x, y, "".join(p), i))


# ------------------------------------------------------------------ robots (visual dressing only)
def terra_body():
    orange, dark = mat((0.95, 0.38, 0.05), rough=0.45, metal=0.3), mat((0.05, 0.05, 0.06), rough=0.9)
    steel = mat((0.55, 0.58, 0.62), rough=0.35, metal=0.8)
    p = []
    for s in (-1, 1):
        p.append(box((0.19, 0.035, 0.045), dark, (0, s * 0.072, 0.028)))
        p += [cyl(0.026, 0.040, dark, (dx, s * 0.072, 0.028), (1, 0, 0, 1.5708)) for dx in (-0.095, 0.095)]
        p += [cyl(0.013, 0.044, steel, (dx, s * 0.072, 0.028), (1, 0, 0, 1.5708)) for dx in (-0.095, -0.032, 0.032, 0.095)]
        p.append(box((0.17, 0.040, 0.008), orange, (0, s * 0.072, 0.059)))
    p += [box((0.15, 0.095, 0.030), orange, (0, 0, 0.072)),
          box((0.012, 0.075, 0.016), mat((1, 1, 0.8), glow=(1, 0.95, 0.6)), (0.080, 0, 0.070)),
          cyl(0.030, 0.022, dark, (0, 0, 0.098)), cyl(0.024, 0.006, mat((0.1, 0.7, 1), glow=(0.05, 0.4, 0.7)), (0, 0, 0.102)),
          cyl(0.0025, 0.12, steel, (-0.035, 0.028, 0.14)), ball(0.008, mat((1, 0.1, 0.05), glow=(0.9, 0.05, 0)), (-0.035, 0.028, 0.20))]
    return "".join(p)


def serpent_body():
    teal, dark = mat((0.04, 0.62, 0.55), rough=0.35, metal=0.5), mat((0.05, 0.07, 0.09), rough=0.8)
    p = []
    for k, dx in enumerate((-0.085, -0.045, -0.005, 0.035)):
        r = 0.022 + 0.002 * k
        p += [capsule(r, 0.012, teal, (dx, 0, 0.042)), cyl(r * 0.72, 0.010, dark, (dx + 0.020, 0, 0.042), (0, 1, 0, 1.5708)),
              box((0.012, 0.006, 0.004), mat((0.4, 1, 0.9), glow=(0.1, 0.8, 0.6)), (dx, 0, 0.042 + r))]
    p += [capsule(0.029, 0.026, teal, (0.078, 0, 0.044)), ball(0.011, mat((0.02, 0.02, 0.03), rough=0.1), (0.108, 0, 0.047))]
    p += [ball(0.0055, mat((1, 1, 0.8), glow=(1, 0.9, 0.5)), (0.102, s * 0.019, 0.050)) for s in (-1, 1)]
    return "".join(p)


def aero_node(x, y, camera_line):
    white, blue = mat((0.88, 0.90, 0.93), rough=0.3, metal=0.4), mat((0.05, 0.45, 0.85), rough=0.3, metal=0.5)
    dark = mat((0.06, 0.06, 0.08), rough=0.6)
    p = [capsule(0.075, 0.13, white, (0, 0, 0)), box((0.14, 0.09, 0.03), blue, (-0.01, 0, 0.068)),
         ball(0.038, dark, (0.11, 0, -0.035)), ball(0.014, mat((0.1, 0.6, 1), rough=0.05, glow=(0, 0.2, 0.5)), (0.142, 0, -0.04))]
    for a in (0.785, 2.356, 3.927, 5.498):
        px, py = 0.27 * math.cos(a), 0.27 * math.sin(a)
        led = mat((1, 0.1, 0.1), glow=(1, 0, 0)) if math.cos(a) < 0 else mat((0.2, 1, 0.3), glow=(0, 1, 0.2))
        p += [box((0.27, 0.028, 0.018), dark, (px / 2, py / 2, 0.01), (0, 0, 1, a)), cyl(0.032, 0.055, blue, (px, py, 0.025)),
              ball(0.012, led, (px, py, -0.012)),
              shape("Cylinder { radius 0.135 height 0.004 }", mat((0.8, 0.85, 0.9), alpha=0.82), (px, py, 0.064))]
    for k, a in enumerate((0.785, 2.356, 3.927, 5.498)):
        px, py = 0.27 * math.cos(a), 0.27 * math.sin(a)
        p.append("DEF PROP_%d Pose { translation %.3f %.3f 0.062 children [ %s] }\n" % (k, px, py, box((0.25, 0.022, 0.004), dark, (0, 0, 0))))
    p += [box((0.20, 0.014, 0.014), dark, (0, s * 0.085, -0.10)) for s in (-1, 1)]
    p += [box((0.012, 0.012, 0.07), dark, (dx, s * 0.085, -0.066)) for s in (-1, 1) for dx in (-0.06, 0.06)]
    return ('DEF AERO Robot { translation %.3f %.3f 0.12 name "AERO" controller "aero_controller" controllerArgs ["gated"] supervisor TRUE\n'
            '  children [\n%s%s  ]\n}\n' % (x, y, "".join(p), camera_line))


# ------------------------------------------------------------------ furniture (REAL obstacles)
def furniture(kind, i, x, y, yaw):
    wood, dark = mat(tex="wood"), mat((0.12, 0.12, 0.13), rough=0.7)
    if kind == "desk":          # local: x along the wall, +y into the room
        size, p = (0.70, 0.30, 0.34), [box((0.70, 0.30, 0.03), wood, (0, 0, 0.33)),
                                       box((0.03, 0.28, 0.32), wood, (-0.33, 0, 0.16)), box((0.20, 0.28, 0.32), wood, (0.23, 0, 0.16)),
                                       box((0.22, 0.02, 0.15), dark, (0, -0.05, 0.45)), box((0.20, 0.004, 0.12), mat((0.1, 0.3, 0.5), glow=(0.02, 0.1, 0.2)), (0, -0.038, 0.45))]
    elif kind == "bed":
        size, p = (0.90, 0.34, 0.20), [box((0.90, 0.34, 0.16), wood, (0, 0, 0.08)), box((0.86, 0.31, 0.06), mat((0.85, 0.87, 0.9)), (0, 0, 0.18)),
                                       box((0.18, 0.26, 0.05), mat((0.97, 0.97, 0.95)), (-0.32, 0, 0.23)), box((0.50, 0.33, 0.03), mat((0.20, 0.35, 0.65)), (0.17, 0, 0.215)),
                                       box((0.05, 0.34, 0.38), wood, (-0.45, 0, 0.19))]
    elif kind == "sofa":
        cloth = mat((0.45, 0.12, 0.14), rough=0.95)
        size, p = (0.80, 0.34, 0.20), [box((0.80, 0.34, 0.16), cloth, (0, 0, 0.09)), box((0.80, 0.10, 0.22), cloth, (0, -0.12, 0.27)),
                                       box((0.10, 0.34, 0.10), cloth, (-0.35, 0, 0.21)), box((0.10, 0.34, 0.10), cloth, (0.35, 0, 0.21)),
                                       box((0.28, 0.22, 0.04), mat((0.62, 0.22, 0.2)), (-0.15, 0.03, 0.19)), box((0.28, 0.22, 0.04), mat((0.62, 0.22, 0.2)), (0.15, 0.03, 0.19))]
    elif kind == "shelf":
        size, p = (0.60, 0.22, 0.80), [box((0.03, 0.22, 0.80), wood, (s * 0.29, 0, 0.40)) for s in (-1, 1)]
        p += [box((0.60, 0.22, 0.025), wood, (0, 0, z)) for z in (0.14, 0.40, 0.66, 0.80)] + [box((0.57, 0.02, 0.80), wood, (0, -0.10, 0.40))]
        rng = random.Random(i)
        for z in (0.16, 0.42):
            p += [box((0.04, 0.14, rng.uniform(0.12, 0.2)), mat((rng.random(), rng.random() * 0.6, rng.random())), (-0.22 + 0.055 * k, 0, z + 0.09)) for k in range(rng.randint(5, 9))]
        p.append(box((0.57, 0.20, 0.11), wood, (0, 0, 0.07)))
    else:                        # cabinet
        size, p = (0.45, 0.28, 0.55), [box((0.45, 0.28, 0.55), mat((0.38, 0.45, 0.50), rough=0.4, metal=0.6), (0, 0, 0.275))]
        p += [box((0.37, 0.006, 0.012), dark, (0, 0.142, z)) for z in (0.18, 0.33, 0.48)]
    return ('Solid { translation %.3f %.3f 0 rotation 0 0 1 %.4f children [\n%s] name "furniture_%d"\n'
            '  boundingObject Pose { translation 0 0 %.3f children [ Box { size %.2f %.2f %.2f } ] } }\n'
            % (x, y, yaw, "".join(p), i, size[2] / 2, *size))


def place_furniture(plan, limit=22):
    """Against a continuous wall, away from doors, victims, base, rubble and the low opening."""
    cs, out, used = plan.cell, [], []
    keep = [(v["x"], v["y"]) for v in plan.victims] + list(plan.bases)
    keep += [plan.centre(ix, iy) for iy in range(plan.h) for ix in range(plan.w) if plan.classes[iy, ix] == CRAWL]
    cand = []
    for iy in range(2, plan.h - 2):
        for ix in range(2, plan.w - 2):
            if 5.0 < (iy + 0.5) * cs < 7.6:          # keep the main corridor clear
                continue
            for dx, dy, yaw in ((0, -1, 0.0), (0, 1, math.pi), (-1, 0, -math.pi / 2), (1, 0, math.pi / 2)):
                ax, ay = abs(dy), abs(dx)            # direction along the wall
                if all(plan.classes[iy + k * ay, ix + k * ax] == FREE
                       and plan.classes[iy + dy + k * ay, ix + dx + k * ax] == WALL
                       and plan.classes[iy - dy + k * ay, ix - dx + k * ax] == FREE for k in (-1, 0, 1)):
                    x, y = plan.centre(ix, iy)
                    cand.append((x + dx * 0.08, y + dy * 0.08, yaw))
    random.Random(5).shuffle(cand)
    kinds = ["desk", "shelf", "bed", "cabinet", "sofa"]
    for x, y, yaw in cand:
        if len(out) >= limit:
            break
        if any(math.hypot(x - a, y - b) < 1.15 for a, b in keep) or any(math.hypot(x - a, y - b) < 1.4 for a, b in used):
            continue
        used.append((x, y))
        k = len(out)
        out.append(furniture(kinds[k % len(kinds)], k, x, y, yaw))
        # flat rug in front, picture on the wall above (neither is at LiDAR height)
        col = [(0.55, 0.14, 0.12), (0.12, 0.30, 0.45), (0.45, 0.38, 0.18)][k % 3]
        out.append("Pose { translation %.3f %.3f 0.006 rotation 0 0 1 %.4f children [ %s%s] }\n"
                   % (x, y, yaw, box((0.75, 0.45, 0.003), mat(col, rough=1), (0, 0.42, 0)),
                      box((0.32, 0.02, 0.22), mat((0.9, 0.85, 0.6), glow=(0.05, 0.04, 0.02)), (0, -0.165, 0.70))
                      if kinds[k % len(kinds)] not in ("shelf", "cabinet") else ""))
    return out


# ------------------------------------------------------------------ city
def city(W, H):
    rng = random.Random(11)
    p = [box((W + 34, H + 30, 0.05), mat((0.30, 0.31, 0.28), rough=1), (W / 2, H / 2, -0.14))]
    road, walk = mat(tex="asphalt", scale=(14, 1), rough=0.95), mat(tex="concrete", scale=(20, 1))
    paint = mat((0.95, 0.85, 0.35), glow=(0.15, 0.12, 0.02))
    for cy, sign in ((-3.6, -1), (H + 3.6, 1)):
        p.append(box((W + 30, 3.4, 0.02), road, (W / 2, cy, -0.09)))
        p.append(box((W + 12, 1.5, 0.06), walk, (W / 2, cy - sign * 2.45, -0.08)))
        p += [box((0.9, 0.10, 0.01), paint, (x, cy, -0.075)) for x in range(-13, int(W) + 15, 2)]
    for cx in (-3.6, W + 3.6):
        p.append(box((3.4, H + 26, 0.02), mat(tex="asphalt", scale=(1, 12), rough=0.95), (cx, H / 2, -0.088)))
        p += [box((0.10, 0.9, 0.01), paint, (cx, y, -0.072)) for y in range(-9, int(H) + 11, 2)]
    for k in range(7):                                     # zebra crossing in front of the building
        p.append(box((0.28, 3.0, 0.01), mat((0.9, 0.9, 0.9)), (W / 2 - 1.8 + 0.6 * k, -3.6, -0.072)))

    def block(x, y, w, d, h, tint, tilt=0.0):
        r = (1, 0, 0, tilt) if tilt else None
        p.append(box((w, d, h), mat(tint, "facade", (max(1, round(w / 3)), max(1, round(h / 2.5)))), (x, y, h / 2 - 0.1), r))
        p.append(box((w + 0.25, d + 0.25, 0.18), mat((0.2, 0.2, 0.22)), (x, y, h - 0.02), r))
        p.append(box((w * 0.3, d * 0.3, 0.45), mat((0.4, 0.42, 0.45), metal=0.6), (x + w * 0.2, y, h + 0.25)))
    tints = [(1, 0.92, 0.82), (0.75, 0.82, 0.95), (1, 0.78, 0.68), (0.85, 0.9, 0.82)]
    x = -12.0
    while x < W + 10:                                      # back row (north): tall
        w = rng.uniform(3.6, 5.6)
        block(x + w / 2, H + 9.0 + rng.uniform(-0.4, 0.4), w, 4.0, rng.uniform(3.5, 8.0), rng.choice(tints))
        x += w + rng.uniform(0.5, 1.1)
    for side in (-8.6, W + 8.6):                           # west and east rows
        y = -2.0
        while y < H + 3:
            d = rng.uniform(3.2, 4.6)
            block(side, y + d / 2, 4.0, d, rng.uniform(2.5, 6.0), rng.choice(tints))
            y += d + 0.9
    for i, x in enumerate((-6, 1, 19, 26)):                # front: low ones so the view stays open
        block(x, -9.0, 4.5, 3.0, 1.6 + 0.4 * (i % 2), tints[i])
    lamp = mat((1, 0.93, 0.7), glow=(1, 0.8, 0.35))
    pole = mat((0.18, 0.2, 0.22), metal=0.7, rough=0.4)
    for k, x in enumerate(range(-1, int(W) + 3, 5)):
        for y, s in ((-1.55, -1), (H + 1.55, 1)):
            tilt = (1, 0, 0, 0.35) if (k, s) == (2, -1) else None          # one bent by the quake
            p += [cyl(0.05, 2.6, pole, (x, y, 1.2), tilt), box((0.12, 0.6, 0.07), pole, (x, y + s * 0.25, 2.5)),
                  box((0.16, 0.24, 0.05), lamp, (x, y + s * 0.5, 2.45))]
    for x, y, col in ((3.0, -3.0, (0.85, 0.06, 0.05)), (14.5, -4.3, (0.95, 0.95, 0.97)), (W + 3.0, 8.5, (0.95, 0.7, 0.05)), (-4.2, 3.0, (0.1, 0.25, 0.55))):
        yaw = (0, 0, 1, 1.5708) if x > W or x < 0 else None
        p.append("Pose { translation %.2f %.2f 0 %schildren [ %s] }\n" % (x, y, "rotation 0 0 1 1.5708 " if yaw else "", "".join(
            [box((1.9, 0.9, 0.45), mat(col, rough=0.25, metal=0.4), (0, 0, 0.35)), box((1.0, 0.86, 0.36), mat((0.12, 0.18, 0.25), rough=0.1, metal=0.5), (-0.15, 0, 0.74)),
             box((0.3, 0.5, 0.09), mat((1, 0.1, 0.1), glow=(0.9, 0, 0)), (-0.15, 0, 0.97))] +
            [cyl(0.2, 0.14, mat((0.04, 0.04, 0.04)), (dx, s * 0.46, 0.14), (1, 0, 0, 1.5708)) for dx in (-0.62, 0.62) for s in (-1, 1)])))
    for _ in range(170):                                   # rubble spilled outside the damaged building
        side = rng.random()
        if side < 0.4:
            x, y = rng.uniform(-1, W + 1), rng.choice([rng.uniform(-1.3, -0.15), rng.uniform(H + 0.15, H + 1.3)])
        else:
            x, y = rng.choice([rng.uniform(-1.4, -0.15), rng.uniform(W + 0.15, W + 1.4)]), rng.uniform(-1, H + 1)
        s = rng.uniform(0.07, 0.34)
        p.append(box((s, s * rng.uniform(0.5, 1.6), s * 0.6), mat(tex=rng.choice(["concrete", "concrete", "brick"])), (x, y, s * 0.2),
                     (rng.random(), rng.random(), 1, rng.uniform(0, 3))))
    for x, y in ((0.6, -1.3), (1.6, -1.6), (2.6, -1.4), (17.5, -1.4), (18.6, -1.7)):
        p += [cyl(0.03, 0.5, mat((1, 0.45, 0)), (x, y, 0.2)), box((0.9, 0.05, 0.12), mat((1, 0.8, 0), glow=(0.2, 0.14, 0)), (x + 0.45, y, 0.38))]
    return "".join(p)


def build(plan_path: str = PLAN) -> str:
    plan = load(plan_path)
    w = build_demo(plan_path)
    W, H, cs = plan.width_m, plan.height_m, plan.cell
    rng = random.Random(21)
    crowns: list = []

    # walls: textured, broken tops; north/west facade stays tall, the rest is cut away for viewing
    def wall(m):
        x, y, rz, sx, sy = float(m[1]), float(m[2]), m[3], float(m[5]), float(m[6])
        tall = (sy <= cs + 1e-6 and y > H - cs) or (sx <= cs + 1e-6 and x < cs)
        h = TALL_H if tall else LOW_H
        tex = "brick" if (x < cs or x > W - cs or y < cs or y > H - cs) else "plaster"
        long = max(sx, sy)
        along = 0.0
        while along < long - 0.2:
            seg = min(rng.uniform(0.25, 0.6), long - along)
            off = -long / 2 + along + seg / 2
            zz = rng.uniform(0.04, 0.34 if tall else 0.20)
            if rng.random() < 0.6:
                size = (seg, sy, zz) if sx >= sy else (sx, seg, zz)
                pos = (x + off, y, h + zz / 2) if sx >= sy else (x, y + off, h + zz / 2)
                crowns.append(box(size, mat(tex=tex), pos))
            along += seg
        if not tall:
            cap = mat((0.20, 0.21, 0.23))
            crowns.append(box((sx + 0.02, sy + 0.02, 0.025), cap, (x, y, h + 0.012)))
        look = mat(tex=tex, scale=(max(1, round(long)), 1 if not tall else 2))
        return ('Solid {\n  translation %.3f %.3f %.3f\n  children [ Shape { appearance %s geometry Box { size %.3f %.3f %.3f } } ]\n'
                '  name "%s"\n  boundingObject Box { size %.3f %.3f %.3f }\n}\n' % (x, y, h / 2, look, sx, sy, h, m[8], sx, sy, h))

    w, n = re.subn(r'Solid \{\n  translation ([\d.]+) ([\d.]+) [\d.]+\n  rotation [\d. ]+?([\d.]+)\n  children \[\n    Shape \{\n'
                   r'      appearance PBRAppearance \{[^\n]*\}\n      geometry Box \{ size (?:)()([\d.]+) ([\d.]+) [\d.]+ \}\n'
                   r'    \}\n  \]\n  name "((?:wall)_\d+)"\n  boundingObject Box \{[^\n]*\}\n\}\n',
                   lambda m: wall((None, m[1], m[2], m[3], m[4], m[5], m[6], None, m[7])), w)
    assert n > 10, "wall pattern did not match"
    w = re.sub(r'(translation [\d.]+ [\d.]+ )1\.2 children \[ Pose \{ translation 0\.000 0\.000 0\.000 (.*?)size 0\.500 0\.100 2\.400(.*?)(name "crawl_\d+_\d+" boundingObject Box \{ size 0\.50 0\.1 )2\.4',
               r'\g<1>0.5 children [ Pose { translation 0.000 0.000 0.000 \g<2>size 0.500 0.100 1.000\g<3>\g<4>1.0', w)

    # rubble looks like broken concrete and brick
    w = re.sub(r'(DEF RUB_(\d+) Solid \{.*?)appearance PBRAppearance \{[^\n]*?\}',
               lambda m: m[1] + "appearance " + mat(tex="brick" if int(m[2]) % 4 == 0 else "concrete"), w, flags=re.S)
    # floor texture
    w = re.sub(r'appearance PBRAppearance \{ baseColor 0\.300 0\.300 0\.320 roughness 1\.0 metalness 0 \}',
               "appearance " + mat((0.8, 0.8, 0.82), "tile", (16, 10)), w)
    # human victims
    for v in plan.victims:
        w, k = re.subn(r'DEF VICTIM_%d Solid \{.*?name "victim_%d"\n\}\n' % (v["id"], v["id"]),
                       lambda m: victim(v["id"], v["x"], v["y"]), w, flags=re.S)
        assert k == 1
    # robot dressing (devices and names unchanged)
    w = w.replace('  extensionSlot [\n', '  extensionSlot [\n' + terra_body(), 1)
    start = w.index("DEF SERPENT Robot")
    a = w.index("  children [\n", start) + len("  children [\n")
    b = w.index("HingeJoint", a)
    w = w[:a] + serpent_body() + w[b:]
    cam = re.search(r'DEF AERO Robot.*?(Camera \{.*?recognition Recognition \{[^}]*\} \}\n)', w, flags=re.S)[1]
    w = re.sub(r'DEF AERO Robot \{.*?\n  \]\n\}\n', lambda m: aero_node(2.0, 2.35, cam), w, flags=re.S)
    w = w.replace("skyColor [ 0.03 0.04 0.07 ]", "skyColor [ 0.16 0.19 0.27 ]").replace("visibilityRange 45", "visibilityRange 110")

    deco = [city(W, H)] + crowns
    for x0, x1, y0, y1, tex, sc in ((0.5, 6.5, 7.5, 11.5, "wood", (6, 4)), (7.0, 13.0, 0.5, 5.0, "wood", (6, 4)),
                                    (0.5, 19.5, 5.5, 7.0, "concrete", (14, 1))):
        deco.append(box((x1 - x0, y1 - y0, 0.004), mat(tex=tex, scale=sc), ((x0 + x1) / 2, (y0 + y1) / 2, 0.002)))
    for iy in range(plan.h):                               # hazard stripes around the danger zone (flat)
        for ix in range(plan.w):
            if plan.classes[iy, ix] == DANGER:
                x, y = plan.centre(ix, iy)
                deco.append(box((0.62, 0.07, 0.004), mat((1, 0.75, 0), glow=(0.25, 0.16, 0)), (x, y, 0.016), (0, 0, 1, 0.785)))
    out = w + "\nPose { children [\n" + "".join(deco) + "] }\n"
    for i, (x, y) in enumerate(((5.0, 3.0), (15.5, 6.3), (9.0, 11.3), (-2.0, 9.0), (21.5, 3.0))):
        for k in range(5):
            out += ('DEF SMOKE_%d Pose { translation %.2f %.2f -5 children [ Shape { appearance %s geometry Sphere { radius %.2f subdivision 1 } castShadows FALSE } ] }\n'
                    % (i * 5 + k, x, y, mat((0.32, 0.30, 0.29), rough=1, alpha=0.78), 0.2 + 0.07 * k))
    out += "".join(place_furniture(plan))
    out = out.replace("color 1 0.05 0.02 intensity 4 radius 5", "color 1 0.05 0.02 intensity 1.3 radius 4")
    return out


PROJ = """Webots Project File version R2025a
renderingDevicePerspectives: TERRA:camera;0;1;0;0
renderingDevicePerspectives: TERRA:rcam;0;1;0;0
renderingDevicePerspectives: SERPENT:rcam;0;1;0;0
renderingDevicePerspectives: AERO:rcam;0;1;0;0
"""


def main():
    with open("worlds/.resq_city.wbproj", "w", encoding="utf-8", newline="\n") as f:
        f.write(PROJ)                       # hides the camera overlay windows
    with open(OUT, "w", encoding="utf-8", newline="\n") as f:
        f.write(build())
    print("wrote", OUT)


if __name__ == "__main__":
    main()
