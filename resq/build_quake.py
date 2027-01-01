"""worlds/resq_quake.wbt: intact building -> earthquake -> collapsed building (same plan and mission).

    python -m resq.build_quake

Photo-textured models come from the official Webots R2025a asset library (EXTERNPROTO https URLs);
Webots downloads them once and caches them, so the FIRST load needs internet.
The collapse is SCRIPTED animation. Everything that ends up at robot height inside the building is a
real static obstacle (bounding box); thin fragments lying flat on the floor are visual only.
"""
from __future__ import annotations

import math
import random
import re

from .build_city import PROJ, aero_node, box, build as build_city, cyl, mat, terra_body  # noqa: F401
from .floorplan import CRAWL, DANGER, FREE, WALL, load

PLAN, OUT = "floorplans/resq_demo.txt", "worlds/resq_quake.wbt"
STUMP, FULL = 0.6, 2.4
LIB = "https://raw.githubusercontent.com/cyberbotics/webots/R2025a/projects/"
PROTOS = ["objects/backgrounds/protos/TexturedBackground", "objects/backgrounds/protos/TexturedBackgroundLight",
          "humans/skin_animated_humans/protos/CharacterSkin", "objects/rocks/protos/Rock",
          "appearances/protos/RoughConcrete", "appearances/protos/Roughcast",
          "objects/living_room_furniture/protos/Sofa", "objects/bedroom/protos/Bed", "objects/chairs/protos/Chair",
          "objects/tables/protos/Table", "objects/cabinet/protos/Cabinet",
          "vehicles/protos/tesla/TeslaModel3Simple", "objects/buildings/protos/CommercialBuilding"]
rng = random.Random(42)
_n = [0]


_hidden = [0]


def _hide():
    _hidden[0] += 1
    return _hidden[0] - 1


def uid(prefix):
    _n[0] += 1
    return "%s%d" % (prefix, _n[0])


def concrete(c=(1, 1, 1), s=1.0):
    return "RoughConcrete { colorOverride %.2f %.2f %.2f textureTransform TextureTransform { scale %.2f %.2f } }" % (*c, s, s)


def plaster(c, sx=1.0, sy=1.0):
    return "Roughcast { colorOverride %.2f %.2f %.2f textureTransform TextureTransform { scale %.2f %.2f } }" % (*c, sx, sy)


def shape(geom, app, at=(0, 0, 0), rot=None):
    r = "rotation %.3f %.3f %.3f %.3f " % rot if rot else ""
    return "Pose { translation %.3f %.3f %.3f %schildren [ Shape { appearance %s geometry %s } ] }\n" % (*at, r, app, geom)


def bx(size, app, at, rot=None):
    return shape("Box { size %.3f %.3f %.3f }" % size, app, at, rot)


def broken_slab(sx, sy, th, app=None, at=(0, 0, 0), rot=None):
    """Irregular concrete slab (jagged outline, rough faces) as an IndexedFaceSet."""
    pts = []
    for k, (ax, ay, bx_, by) in enumerate(((-1, -1, 1, -1), (1, -1, 1, 1), (1, 1, -1, 1), (-1, 1, -1, -1))):
        for i in range(4):
            f = i / 4.0
            x, y = (ax + (bx_ - ax) * f) * sx / 2, (ay + (by - ay) * f) * sy / 2
            j = 0.0 if i == 0 else 0.10
            pts.append((x * (1 - rng.uniform(0, j)), y * (1 - rng.uniform(0, j))))
    n, jz = len(pts), min(0.012, th * 0.2)
    coords = ["%.3f %.3f %.3f" % (x, y, th / 2 + rng.uniform(-jz, jz)) for x, y in pts]
    coords += ["%.3f %.3f %.3f" % (x * 0.96, y * 0.96, -th / 2 + rng.uniform(-jz, jz)) for x, y in pts]
    faces = [list(range(n)), [n + i for i in reversed(range(n))]]
    faces += [[i, n + i, n + (i + 1) % n, (i + 1) % n] for i in range(n)]
    uv = ["%.3f %.3f" % (x, y) for x, y in pts] * 2
    idx = " ".join(" ".join(map(str, f)) + " -1" for f in faces)
    geom = ("IndexedFaceSet { coord Coordinate { point [ %s ] } texCoord TextureCoordinate { point [ %s ] } "
            "coordIndex [ %s ] texCoordIndex [ %s ] creaseAngle 0 }" % (", ".join(coords), ", ".join(uv), idx, idx))
    return shape(geom, app or concrete(), at, rot)


def rebar(x, y, z, n=3, length=0.3):
    rust = mat((0.30, 0.13, 0.07), rough=0.6, metal=0.7)
    return "".join(cyl(0.006, length, rust, (x + rng.uniform(-.1, .1), y + rng.uniform(-.1, .1), z),
                       (rng.random() - .5, rng.random() - .5, 0.1, rng.uniform(0.5, 1.4))) for _ in range(n))


def rock(x, y, z, scale, flat=False):
    return ('Rock { translation %.3f %.3f %.3f rotation 0 0 1 %.2f name "%s" type "%s" scale %.2f }\n'
            % (x, y, z, rng.uniform(0, 6.28), uid("rk"), "flat" if flat else "regular", scale))


def obstacle(name, x, y, size, yaw=0.0, children="", hide=None):
    if hide is not None:
        children = "DEF HIDE_%d Pose { children [\n%s] }\n" % (hide, children)
    return ('Solid { translation %.3f %.3f 0 rotation 0 0 1 %.4f children [\n%s] name "%s"\n'
            '  boundingObject Pose { translation 0 0 %.3f children [ Box { size %.2f %.2f %.2f } ] } }\n'
            % (x, y, yaw, children, name, size[2] / 2, *size))


# ------------------------------------------------------------------ people trapped under debris
def head_direction(plan, x, y):
    """The side of the victim with the most open floor (the head will point that way)."""
    best = (-1, 0.0)
    for yaw in (0.0, math.pi / 2, math.pi, -math.pi / 2):
        free = 0
        for k in range(1, 9):
            px, py = x + 0.25 * k * math.cos(yaw), y + 0.25 * k * math.sin(yaw)
            ix, iy = int(px / plan.cell), int(py / plan.cell)
            if not (0 <= ix < plan.w and 0 <= iy < plan.h) or plan.classes[iy, ix] != FREE:
                break
            free += 1
        if free > best[0]:
            best = (free, yaw)
    return best[1]


def trapped(plan, i, x, y):
    """Local frame: head at -x, legs at +x. Odd ids: slab on the legs. Even ids: buried in a void."""
    model = ["Anthony", "Sandra", "Robert", "Sophia"][(i - 1) % 4]
    yaw = head_direction(plan, x, y) + math.pi
    c, s = math.cos(yaw), math.sin(yaw)
    w = lambda lx, ly: (x + lx * c - ly * s, y + lx * s + ly * c)
    person = ('DEF VICTIM_%d Robot { translation %.3f %.3f 0 rotation 0 0 1 %.4f name "victim_%d" model "victim" controller "victim_pose"\n'
              '  recognitionColors [ 1 0.45 0 ]\n  children [ DEF SKIN_%d CharacterSkin { translation 0.5 0 0.09 rotation 0 0 1 1.5708 '
              'scale 0.66 0.66 0.66 name "skin" model "%s" } ]\n'
              '  boundingObject Pose { translation -0.2 0 0.08 children [ Box { size 0.5 0.3 0.14 } ] } }\n'
              % (i, x, y, yaw, i, i - 1, model))
    debris, solid = "", ""
    if i % 2:
        debris = (broken_slab(0.80, 0.80, 0.08, at=(0.42, 0, 0.24), rot=(0, 1, 0, 0.48)) + rebar(0.1, 0.25, 0.40)
                  + broken_slab(0.25, 0.2, 0.05, at=(0.15, -0.42, 0.04), rot=(1, 0, 0, 0.3)))
        ox, oy = w(0.80, 0)
        solid = obstacle("trap_%d" % i, ox, oy, (0.20, 0.76, 0.16), yaw, rock(0, 0.25, 0.06, 1.6) + rock(0, -0.2, 0.05, 1.3, True), hide=_hide())
    else:
        debris = (broken_slab(1.45, 0.95, 0.09, at=(0.0, 0, 0.50), rot=(1, 0.25, 0, 0.07)) + rebar(-0.65, 0.3, 0.52)
                  + rebar(-0.65, -0.3, 0.50) + broken_slab(0.5, 0.4, 0.06, at=(0.25, 0.1, 0.57), rot=(0, 0, 1, 0.6)))
        for k, (lx, ly, sx, sy) in enumerate(((0.25, 0.44, 0.45, 0.14), (0.25, -0.44, 0.45, 0.14), (0.72, 0.0, 0.12, 0.55))):
            ox, oy = w(lx, ly)
            solid += obstacle("trap_%d_%d" % (i, k), ox, oy, (sx, sy, 0.44), yaw,
                              bx((sx, sy, 0.22), concrete(), (0, 0, 0.11)) + broken_slab(sx, sy, 0.18, at=(0.01, 0, 0.33), rot=(0, 0, 1, 0.1)), hide=_hide())
    cover = ("DEF TRAP_%d Pose { translation %.3f %.3f 0 rotation 0 0 1 %.4f children [\n%s] }\n" % (i - 1, x, y, yaw, debris))
    return person, cover, solid


# ------------------------------------------------------------------ furniture (real Webots models)
def furniture(plan):
    cs = plan.cell
    keep = [(v["x"], v["y"]) for v in plan.victims] + list(plan.bases)
    keep += [plan.centre(ix, iy) for iy in range(plan.h) for ix in range(plan.w) if plan.classes[iy, ix] == CRAWL]
    # name, half length along the wall, depth, node template
    kinds = [("bed", 1.05, 1.9, 'Bed { translation %.3f %.3f 0 rotation 0 0 1 %.4f name "%s" }', 1.0),
             ("sofa", 0.55, 0.9, 'Sofa { translation %.3f %.3f 0 rotation 0 0 1 %.4f name "%s" }', 0.45),
             ("table", 0.45, 0.6, 'Table { translation %.3f %.3f 0 rotation 0 0 1 %.4f name "%s" size 0.5 0.8 0.55 }', 0.3),
             ("cabinet", 0.45, 0.45, 'Cabinet { translation %.3f %.3f 0 rotation 0 0 1 %.4f name "%s" }', 0.22),
             ("chair", 0.25, 0.45, 'Chair { translation %.3f %.3f 0 rotation 0 0 1 %.4f name "%s" }', 0.3)]
    used, out, count, chairs = [], [], 0, 0

    def free_at(px, py):
        ix, iy = int(px / cs), int(py / cs)
        return 0 <= ix < plan.w and 0 <= iy < plan.h and plan.classes[iy, ix] == FREE

    cells = [(ix, iy) for iy in range(1, plan.h - 1) for ix in range(1, plan.w - 1)]
    rng.shuffle(cells)
    plan_list = [0, 1, 3, 2, 4, 1, 3, 4, 2, 4, 3, 2]
    for kind_i in plan_list:
        name, half, depth, tpl, off = kinds[kind_i]
        for ix, iy in cells:
            x, y = plan.centre(ix, iy)
            if 4.9 < y < 7.7:
                continue
            ok = None
            for dx, dy, yaw in ((0, -1, math.pi / 2), (0, 1, -math.pi / 2), (-1, 0, 0.0), (1, 0, math.pi)):
                wx, wy = x + dx * cs, y + dy * cs
                if free_at(wx, wy) or plan.classes[int(wy / cs), int(wx / cs)] != WALL:
                    continue
                tx, ty = abs(dy), abs(dx)
                edge = (x + dx * cs / 2, y + dy * cs / 2)          # wall face
                pts = [(edge[0] - dx * d + tx * a, edge[1] - dy * d + ty * a)
                       for a in (-half - 0.3, -half / 2, 0, half / 2, half + 0.3) for d in (0.1, depth / 2, depth + 0.45)]
                if all(free_at(*p) for p in pts):
                    ok = (edge[0] - dx * (off + 0.03), edge[1] - dy * (off + 0.03), yaw)
                    break
            if ok is None or any(math.hypot(ok[0] - a, ok[1] - b) < 1.0 + half for a, b in keep) \
                    or any(math.hypot(ok[0] - a, ok[1] - b) < half + h2 + 0.6 for a, b, h2 in used):
                continue
            used.append((ok[0], ok[1], half))
            tag = "CHAIR_%d" % chairs if name == "chair" else "FURN_%d" % count
            chairs, count = chairs + (name == "chair"), count + (name != "chair")
            out.append("DEF %s %s\n" % (tag, tpl % (ok[0], ok[1], ok[2], uid(name))))
            break
    return "".join(out)


# ------------------------------------------------------------------ building: walls, windows, roof
def walls(plan, w):
    """Replaces every wall Solid with a broken stump (real) + an upper part that collapses (visual)."""
    W, H, cs = plan.width_m, plan.height_m, plan.cell
    uppers, fixed = [], []

    def one(m):
        x, y, sx, sy, name = float(m[1]), float(m[2]), float(m[3]), float(m[4]), m[5]
        outer = x < cs or x > W - cs or y < cs or y > H - cs
        along_x = sx >= sy
        length, thick = max(sx, sy), min(sx, sy)
        app = plaster((0.93, 0.86, 0.72) if outer else (0.92, 0.91, 0.87))
        u = -length / 2
        while u < length / 2 - 0.08:                                # irregular broken top
            seg = min(rng.uniform(0.14, 0.75), length / 2 - u)
            h = rng.choice((0.02, 0.05, 0.08, 0.14, 0.24, 0.42)) * rng.uniform(0.7, 1.2)
            cx, cy = x + (u + seg / 2 if along_x else 0), y + (0 if along_x else u + seg / 2)
            fixed.append(broken_slab(seg if along_x else thick * 0.9, thick * 0.9 if along_x else seg, h,
                                     app if rng.random() < 0.7 else concrete((0.75, 0.72, 0.68)), (cx, cy, STUMP + h / 2 - 0.02)))
            if rng.random() < 0.12:
                fixed.append(rebar(cx, cy, STUMP + h + 0.05, 2))
            u += seg
        n = max(1, int(round(length / 1.6)))
        for k in range(n):
            a = -length / 2 + (k + 0.5) * length / n
            seg = length / n
            px, py = x + (a if along_x else 0), y + (0 if along_x else a)
            paint = plaster((0.93, 0.86, 0.72) if outer else (0.92, 0.91, 0.87), 1, 1)
            dims = lambda l, z: (l, thick, z) if along_x else (thick, l, z)
            off = lambda d, z: (d, 0, z) if along_x else (0, d, z)
            if outer and seg > 1.1:                                 # window bay
                glass = mat((0.25, 0.40, 0.52), rough=0.03, metal=0.9, alpha=0.25)
                frame = mat((0.92, 0.93, 0.95), rough=0.5)
                parts = (bx(dims(seg, 0.35), paint, off(0, STUMP + 0.175)) + bx(dims(seg, 0.45), paint, off(0, FULL - 0.225))
                         + bx(dims(0.3, 1.0), paint, off(-(seg - 0.3) / 2, 1.45)) + bx(dims(0.3, 1.0), paint, off((seg - 0.3) / 2, 1.45))
                         + bx((seg - 0.6, 0.04, 1.0) if along_x else (0.04, seg - 0.6, 1.0), glass, off(0, 1.45))
                         + bx((0.04, 0.07, 1.0) if along_x else (0.07, 0.04, 1.0), frame, off(0, 1.45))
                         + bx((seg - 0.6, 0.07, 0.04) if along_x else (0.07, seg - 0.6, 0.04), frame, off(0, 1.45)))
            else:
                parts = bx(dims(seg, FULL - STUMP), paint, off(0, (FULL + STUMP) / 2))
            stays = outer and (y > H - cs or x < cs) and rng.random() < 0.3
            uppers.append("DEF %s_%d Pose { translation %.3f %.3f 0 children [\n%s] }\n"
                          % ("KEEP" if stays else "UP", sum(u.startswith("DEF %s_" % ("KEEP" if stays else "UP")) for u in uppers), px, py, parts))
        return ('Solid {\n  translation %.3f %.3f %.3f\n  children [ Shape { appearance %s geometry Box { size %.3f %.3f %.3f } } ]\n'
                '  name "%s"\n  boundingObject Box { size %.3f %.3f %.3f }\n}\n' % (x, y, STUMP / 2, app, sx, sy, STUMP, name, sx, sy, STUMP))

    w, n = re.subn(r'Solid \{\n  translation ([\d.]+) ([\d.]+) [\d.]+\n  children \[ Shape \{ appearance PBRAppearance \{[^\n]*?\} geometry '
                   r'Box \{ size ([\d.]+) ([\d.]+) [\d.]+ \} \} \]\n  name "(wall_\d+)"\n  boundingObject Box \{[^\n]*\}\n\}\n', one, w)
    assert n > 10, "wall pattern did not match"
    return w, "".join(uppers) + "".join(fixed)


def roof(plan):
    W, H = plan.width_m, plan.height_m
    out, nx, ny = [], 8, 5
    dx, dy = W / nx, H / ny
    for j in range(ny):
        for i in range(nx):
            parts = bx((dx + 0.01, dy + 0.01, 0.14), concrete((0.80, 0.78, 0.75), 2), (0, 0, 0))
            if j in (0, ny - 1):
                parts += bx((dx, 0.12, 0.35), plaster((0.85, 0.77, 0.62)), (0, (-1 if j == 0 else 1) * (dy / 2 - 0.06), 0.22))
            if i in (0, nx - 1):
                parts += bx((0.12, dy, 0.35), plaster((0.85, 0.77, 0.62)), ((-1 if i == 0 else 1) * (dx / 2 - 0.06), 0, 0.22))
            if (i * 3 + j) % 11 == 4:
                parts += bx((0.9, 0.7, 0.45), mat((0.72, 0.74, 0.76), rough=0.4, metal=0.7), (0, 0, 0.30))
            if (i, j) in ((1, 3), (6, 1)):
                parts += cyl(0.45, 0.7, mat((0.15, 0.17, 0.2), rough=0.6), (0, 0, 0.42))
            out.append("DEF ROOF_%d Pose { translation %.3f %.3f %.3f children [\n%s] }\n"
                       % (j * nx + i, (i + 0.5) * dx, (j + 0.5) * dy, FULL + 0.07, parts))
    return "".join(out)


def litter(plan):
    """Collapse litter: flat shards and grit on the floor (<= 3 cm, visual only) and beams lying
    across wall stumps ABOVE robot height. Hidden until the quake."""
    W, H, cs = plan.width_m, plan.height_m, plan.cell
    out, count = [], 0
    cols = ((0.80, 0.77, 0.72), (0.62, 0.58, 0.53), (0.86, 0.60, 0.48), (0.93, 0.91, 0.86))
    while count < 240:
        x, y = rng.uniform(0.5, W - 0.5), rng.uniform(0.5, H - 0.5)
        if plan.classes[int(y / cs), int(x / cs)] == WALL:
            continue
        s = rng.choice((0.05, 0.08, 0.12, 0.2)) * rng.uniform(0.7, 1.4)
        out.append(broken_slab(s, s * rng.uniform(0.4, 0.9), 0.018, concrete(rng.choice(cols)), (x, y, 0.012),
                               (0, 0, 1, rng.uniform(0, 6.28))))
        count += 1
    for iy, ix in zip(*(plan.classes == DANGER).nonzero()):
        x, y = plan.centre(int(ix), int(iy))
        out.append(broken_slab(0.55, 0.55, 0.012, concrete((0.22, 0.20, 0.19)), (x, y, 0.006)))
    wood = mat((0.36, 0.23, 0.12), rough=0.85)
    for _ in range(14):
        x, y = rng.uniform(2, W - 2), rng.uniform(1.5, H - 1.5)
        out.append(bx((rng.uniform(1.2, 2.4), 0.09, 0.11), wood if rng.random() < 0.6 else concrete((0.7, 0.68, 0.65)),
                      (x, y, rng.uniform(0.74, 0.95)), (0.08, rng.uniform(-.1, .1), 1, rng.uniform(0, 3.14))))
    return "DEF LITTER_0 Pose { children [\n" + "".join(out) + "] }\n"


def outside(plan):
    W, H = plan.width_m, plan.height_m
    out = []
    asphalt, walk = concrete((0.16, 0.17, 0.19), 12), concrete((0.75, 0.74, 0.72), 14)
    out.append(bx((90, 80, 0.05), concrete((0.45, 0.42, 0.36), 30), (W / 2, H / 2, -0.16)))
    paint = mat((0.95, 0.92, 0.75), rough=0.8)
    for cy, s in ((-4.2, -1), (H + 4.2, 1)):
        out.append(bx((60, 4.0, 0.03), asphalt, (W / 2, cy, -0.11)))
        out.append(bx((W + 8, 2.1, 0.09), walk, (W / 2, cy - s * 3.0, -0.09)))
        out += [bx((1.2, 0.12, 0.006), paint, (x, cy, -0.092)) for x in range(-18, int(W) + 20, 3)]
    for cx in (-4.2, W + 4.2):
        out.append(bx((4.0, 50, 0.03), asphalt, (cx, H / 2, -0.108)))
    out += [bx((0.35, 3.6, 0.006), paint, (W / 2 - 2.4 + 0.75 * k, -4.2, -0.09)) for k in range(7)]
    pole = mat((0.16, 0.17, 0.19), metal=0.8, rough=0.35)
    lamp = mat((1, 0.95, 0.8), glow=(0.7, 0.55, 0.25))
    for x in range(-1, int(W) + 3, 7):
        for y, s in ((-1.9, -1), (H + 1.9, 1)):
            out += [cyl(0.06, 3.4, pole, (x, y, 1.6)), bx((0.1, 0.8, 0.07), pole, (x, y + s * 0.35, 3.3)),
                    bx((0.2, 0.3, 0.07), lamp, (x, y + s * 0.75, 3.24))]
    for _ in range(90):                                          # debris thrown onto the pavement
        side = rng.random()
        x, y = ((rng.uniform(-1, W + 1), rng.choice([rng.uniform(-1.2, -0.15), rng.uniform(H + 0.15, H + 1.2)])) if side < 0.6
                else (rng.choice([rng.uniform(-1.2, -0.15), rng.uniform(W + 0.15, W + 1.2)]), rng.uniform(0, H)))
        s = rng.uniform(0.1, 0.45)
        out.append("DEF FALL_%d Pose { translation %.3f %.3f %.3f children [ %s] }\n"
                   % (sum(o.startswith("DEF FALL_") for o in out), x, y, s * 0.12,
                      broken_slab(s, s * 0.7, s * 0.25, concrete((0.9, 0.75, 0.65) if rng.random() < .5 else (0.8, 0.8, 0.8)),
                                  rot=(rng.random() - .5, rng.random() - .5, 0.2, rng.uniform(0, 0.7)))))
    text = "".join(out)
    text = "Pose { children [\n" + text + "] }\n"
    for k, (x, y, yaw) in enumerate(((2.0, H + 16, math.pi), (19.0, H + 17, math.pi), (-20, 6, 0.0), (40, 6, math.pi), (36, H + 16, math.pi))):
        text += 'CommercialBuilding { translation %.1f %.1f -0.15 rotation 0 0 1 %.3f name "block_%d" }\n' % (x, y, yaw, k)
    for k, (x, y, yaw, col) in enumerate(((-0.5, -5.0, 0.0, "0.7 0.05 0.04"), (15.0, -3.4, math.pi, "0.9 0.9 0.92"),
                                          (W + 4.4, 9.0, 1.45, "0.05 0.15 0.4"), (-4.6, 2.0, -1.62, "0.1 0.1 0.11"))):
        text += ('TeslaModel3Simple { translation %.2f %.2f 0.3 rotation 0 0 1 %.3f color %s name "car_%d" }\n'
                 % (x, y, yaw, col, k))
    return text


def build(plan_path: str = PLAN) -> str:
    global rng
    rng, _n[0], _hidden[0] = random.Random(42), 0, 0
    plan = load(plan_path)
    W, H = plan.width_m, plan.height_m
    w = build_city(plan_path)
    # drop the older decorative layer, boxes-furniture and box victims of resq_city
    w = w[:w.index("\nPose { children [\n")] + "\n"
    w = re.sub(r'DEF VICTIM_\d Solid \{.*?recognitionColors \[ 1 0\.45 0 \] \}\n', "", w, flags=re.S)
    w = re.sub(r'DEF (?:SLAB|SMOKE)_\d+ Pose \{.*?\n(?=DEF|Robot|Solid|PointLight)', "", w, flags=re.S)
    w, stumps = walls(plan, w)
    # wider ground cameras (the drone camera line is separate and unchanged)
    w = re.sub(r'(name "rcam" fieldOfView )1\.4( width 320 height 240\n  recognition Recognition \{ maxRange 4\.0)', r'\g<1>1.9\2', w)
    w = w.replace('controller "disaster_director"', 'controller "quake_director"')
    # realistic rubble: the same real obstacle boxes, clothed in rocks and broken slabs
    k = [0]

    def rubble(m):
        sx, sy, sz = 0.5, 0.5, float(m[3])
        parts = broken_slab(0.46, 0.46, min(sz, 0.5) * 0.45, concrete((0.8, 0.77, 0.73)), (0, 0, -sz / 2 + sz * 0.22))
        parts += rock(rng.uniform(-.08, .08), rng.uniform(-.08, .08), -sz / 2 + 0.12, rng.uniform(2.0, 2.8))
        parts += rock(rng.uniform(-.14, .14), rng.uniform(-.14, .14), -sz / 2 + 0.06, rng.uniform(1.0, 1.6), True)
        parts += broken_slab(0.44, 0.3, 0.07, at=(0, 0, min(sz / 2, 0.1)), rot=(rng.random() - .5, rng.random() - .5, 0.3, rng.uniform(.2, .7)))
        if k[0] % 4 == 0:
            parts += rebar(0, 0, 0.1)
        k[0] += 1
        return m[1] + "  children [\n" + parts + "  ]\n" + m[2]

    w = re.sub(r'(DEF RUB_\d+ Solid \{\n(?:  (?!children)[^\n]*\n)*?)  children \[\n    Shape \{\n      appearance [^\n]*\n'
               r'      geometry Box \{ size [\d.]+ [\d.]+ [\d.]+ \}\n    \}\n  \]\n((?:  [^\n]*\n)*?  boundingObject Box \{ size [\d.]+ [\d.]+ ([\d.]+) \})',
               lambda m: rubble((None, m[1], m[2], m[3])), w)
    assert k[0] > 5, "rubble pattern did not match"
    w = re.sub(r'appearance PBRAppearance \{ baseColor 0\.80 0\.80 0\.82[^\n]*?textureTransform TextureTransform \{ scale [^}]*\} \}',
               "appearance " + concrete((0.78, 0.75, 0.70), 10), w)
    w = re.sub(r'\nFog \{[^}]*\}', "", w)
    # an ordinary, clean tiled floor: damage (cracks, litter) only appears with the quake
    w, nf = re.subn(r'(DEF FLOOR Solid \{.*?|  children \[\n    Shape \{\n      )appearance RoughConcrete \{[^\n]*?\} \}(?=\n      geometry Box \{ size 20\.000 12\.000)',
                    lambda g: g[1] + 'appearance PBRAppearance { baseColor 0.92 0.90 0.86 roughness 0.7 metalness 0 '
                    'baseColorMap ImageTexture { url "textures/tile.png" } textureTransform TextureTransform { scale 16 10 } }', w, flags=re.S)
    assert nf == 1, "floor not found"
    # painted floor tiles out; the known hazard area becomes a dark, broken patch of floor
    w, nm = re.subn(r'(?:DEF \w+ )?Solid \{(?:(?!Solid \{).)*?name "mark_\d+_\d+".*?\n\}\n', "", w, flags=re.S)
    assert nm > 0, "floor marks not found"
    # lighting and sky from the asset library
    w = re.sub(r'\nBackground \{[^}]*\}', "\nTexturedBackground { }\nTexturedBackgroundLight { }", w)
    w = re.sub(r'\n(?:DirectionalLight) \{[^}]*\}', "", w)
    w = w.replace('  coordinateSystem "ENU"', '  coordinateSystem "ENU"\n  optimalThreadCount 1', 1)
    # robots wait on the street; the director brings them to the entry point after the collapse
    w = re.sub(r'(DEF TERRA SurveyorSrv1 \{\n\s+translation )[\d.\-]+ [\d.\-]+', r'\g<1>7.0 -1.9', w)
    w = w.replace("DEF SERPENT Robot { translation 2.750 1.750", "DEF SERPENT Robot { translation 7.700 -1.900")
    w = w.replace("DEF AERO Robot { translation 2.000 2.350 0.12", "DEF AERO Robot { translation 8.600 -1.900 0.12")
    people, covers, solids = zip(*(trapped(plan, v["id"], v["x"], v["y"]) for v in plan.victims))
    extra = ['DEF DUST Fog { color 0.62 0.56 0.47 fogType "EXPONENTIAL2" visibilityRange 0 }\n']
    extra.append("".join(people) + "".join(solids) + "".join(covers))
    extra.append(furniture(plan))
    extra.append("Pose { children [\n" + stumps + "] }\n" if False else stumps)
    extra.append(roof(plan))
    extra.append(litter(plan))
    extra.append(obstacle("parking_pad", 7.8, -1.9, (2.6, 0.9, 0.02), 0.0).replace("translation 7.800 -1.900 0 ", "translation 7.800 -1.900 -0.02 "))
    for i in range(24):
        extra.append("DEF CHIP_%d Pose { translation %.2f %.2f -5 children [ %s] }\n"
                     % (i, rng.uniform(1, W - 1), rng.uniform(1, H - 1), broken_slab(0.22, 0.17, 0.09)))
    cracks = []
    for i, x0 in enumerate((2.5, 6.0, 9.0, 13.5, 17.0)):
        x, z, seg = x0, 0.65, []
        while z < 2.3:
            a = rng.uniform(-0.8, 0.8)
            seg.append(bx((0.025, 0.012, 0.24), mat((0.05, 0.04, 0.035), rough=1), (x + 0.11 * math.sin(a), -0.012, z + 0.1), (0, 1, 0, a)))
            x, z = x + 0.22 * math.sin(a), z + 0.2 * math.cos(a)
        cracks.append("DEF CRACK_%d Pose { translation 0 0 -9 children [\n%s] }\n" % (i, "".join(seg)))
    extra.append("".join(cracks))
    w = w.replace("intensity 1.3 radius 4", "intensity 0.4 radius 3")
    head = "".join('EXTERNPROTO "%s%s.proto"\n' % (LIB, p) for p in PROTOS)
    first = w.index("\n") + 1
    return w[:first] + head + w[first:] + "".join(extra) + outside(plan)


def main():
    with open(OUT, "w", encoding="utf-8", newline="\n") as f:
        f.write(build())
    with open("worlds/.resq_quake.wbproj", "w", encoding="utf-8", newline="\n") as f:
        f.write(PROJ)
    print("wrote", OUT)


if __name__ == "__main__":
    main()
