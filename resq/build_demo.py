"""Builds worlds/resq_demo.wbt (disaster demo) from floorplans/resq_demo.txt.

    python -m resq.build_demo

The older worlds (resq_mission.wbt) are not touched.
"""
from __future__ import annotations

import os
import re

import numpy as np

from .floorplan import CRAWL, RUBBLE, load, to_wbt

PLAN, OUT = "floorplans/resq_demo.txt", "worlds/resq_demo.wbt"


def box(rgb, size, at=(0, 0, 0), extra=""):
    return ("Pose { translation %.3f %.3f %.3f children [ Shape { appearance PBRAppearance { baseColor %.2f %.2f %.2f "
            "roughness 0.6 metalness 0 %s} geometry Box { size %.3f %.3f %.3f } } ] }\n" % (*at, *rgb, extra, *size))


def camera(at, down=False, max_range=4.0):
    rot = "rotation 0 1 0 1.5708 " if down else ""
    return ('Camera { translation %.3f %.3f %.3f %sname "rcam" fieldOfView 1.4 width 320 height 240\n'
            '  recognition Recognition { maxRange %.1f occlusion 1 } }\n' % (*at, rot, max_range))


def serpent(x, y):
    teal, dark = (0.08, 0.72, 0.65), (0.06, 0.08, 0.10)
    segs = "".join(box(teal, (0.046, 0.062, 0.030), (dx, 0, 0.035)) for dx in (-0.072, -0.024, 0.024, 0.072))
    wheel = lambda side, name: (
        'HingeJoint { jointParameters HingeJointParameters { axis 0 1 0 anchor 0 %.3f 0.025 }\n'
        '  device [ RotationalMotor { name "%s" maxVelocity 20 maxTorque 0.2 } ]\n'
        '  endPoint Solid { translation 0 %.3f 0.025 rotation 1 0 0 1.5708 children [ DEF W Shape { '
        'appearance PBRAppearance { baseColor %.2f %.2f %.2f roughness 0.9 metalness 0 } '
        'geometry Cylinder { radius 0.025 height 0.012 } } ]\n'
        '    name "%s wheel" boundingObject Cylinder { radius 0.025 height 0.012 } physics Physics { density -1 mass 0.04 } } }\n'
        % (side, name, side, *dark, name))
    skid = "".join("Pose { translation %.3f 0 0.0085 children [ Sphere { radius 0.008 } ] }\n" % dx for dx in (-0.08, 0.08))
    return ('DEF SERPENT Robot { translation %.3f %.3f 0 name "SERPENT" controller "resq_robot" controllerArgs ["gated"]\n'
            '  contactMaterial "skid"\n  children [\n%s%s%s%s'
            '    GPS { translation 0 0 0.06 name "gps" } Compass { translation 0 0 0.06 name "compass" }\n'
            '    Lidar { translation 0 0 0.075 name "lidar" horizontalResolution 90 fieldOfView 6.28318 numberOfLayers 1 minRange 0.05 maxRange 4.0 }\n'
            '%s  ]\n  boundingObject Group { children [ Pose { translation 0 0 0.035 children [ Box { size 0.19 0.060 0.030 } ] } %s ] }\n'
            '  physics Physics { density -1 mass 0.35 centerOfMass [ 0 0 0.025 ] }\n}\n'
            % (x, y, segs, box(dark, (0.012, 0.04, 0.012), (0.096, 0, 0.042)), wheel(0.05, "left motor"),
               wheel(-0.05, "right motor"), camera((0.10, 0, 0.065)), skid))


def aero(x, y):
    body = box((0.22, 0.74, 0.97), (0.22, 0.22, 0.07))
    body += box((0.1, 0.1, 0.1), (0.62, 0.035, 0.02)) + box((0.1, 0.1, 0.1), (0.035, 0.62, 0.02))
    for px, py in ((0.3, 0), (-0.3, 0), (0, 0.3), (0, -0.3)):
        body += ("Pose { translation %.2f %.2f 0.035 children [ Shape { appearance PBRAppearance { baseColor 0.8 0.85 0.9 "
                 "transparency 0.4 metalness 0 } geometry Cylinder { radius 0.14 height 0.008 } } ] }\n" % (px, py))
    return ('DEF AERO Robot { translation %.3f %.3f 0.1 name "AERO" controller "aero_controller" controllerArgs ["gated"] supervisor TRUE\n'
            '  children [\n%s%s  ]\n}\n' % (x, y, body, camera((0, 0, -0.06), True, 8.0)))


def build(plan_path: str = PLAN) -> str:
    plan = load(plan_path)
    w = to_wbt(plan, "R2025a", seed=1, terra=True, controller="resq_robot", supervisor=False)
    # victims are tagged so that the camera's object recognition can report them
    w = w.replace('  name "victim_', '  model "victim"\n  recognitionColors [ 1 0.45 0 ]\n  name "victim_')
    # rubble gets DEF names so the director can raise it during the collapse
    n = [0]

    def tag(m):
        n[0] += 1
        return "DEF RUB_%d %s" % (n[0] - 1, m.group(0))

    w = re.sub(r'Solid \{\n(?:  [^\n]*\n(?:(?!Solid \{)[^\n]*\n)*?)??(?=  name "rubble_)', tag, w)
    # TERRA: recognition camera + wait for the director
    w = w.replace('  controller "resq_robot"\n', '  controller "resq_robot"\n  controllerArgs ["gated"]\n')
    w = w.replace('  extensionSlot [\n', '  extensionSlot [\n    ' + camera((0.06, 0, 0.12)))
    cs = plan.cell
    extra = []
    for i, (iy, ix) in enumerate(zip(*np.nonzero(plan.classes == CRAWL))):
        x, y = plan.centre(int(ix), int(iy))
        for k, dy in enumerate((-cs / 2 + 0.05, cs / 2 - 0.05)):
            extra.append('Solid { translation %.3f %.3f 1.2 children [ %s ] name "crawl_%d_%d" boundingObject Box { size %.2f 0.1 2.4 } }\n'
                         % (x, y + dy, box((0.42, 0.42, 0.45), (cs, 0.1, 2.4)), i, k, cs))
        extra.append('Solid { translation %.3f %.3f 0.21 children [ %s ] name "crawl_slab_%d" }\n'
                     % (x, y, box((0.55, 0.45, 0.20), (cs, 0.32, 0.12)), i))
    # slabs that stand during the calm phase and fall in the collapse (visual only)
    cells = [(int(ix), int(iy)) for iy, ix in zip(*np.nonzero(plan.classes == RUBBLE))]
    for k, (ix, iy) in enumerate(cells[::4][:12]):
        x, y = plan.centre(ix, iy)
        extra.append('DEF SLAB_%d Pose { translation %.3f %.3f -5 children [ %s ] }\n'
                     % (k, x, y, box((0.62, 0.60, 0.57), (0.45, 0.45, 2.2))))
    for k, (lx, ly) in enumerate(((2.0, 3.2), (7.0, 6.2), (13.0, 6.2), (17.0, 8.0), (10.0, 3.0))):
        extra.append('DEF ALARM_%d PointLight { location %.2f %.2f 2.2 color 1 0.05 0.02 intensity 4 radius 5 on FALSE castShadows FALSE }\n' % (k, lx, ly))
    extra.append('DEF AFTERSHOCK Solid { translation 12.25 6.25 -5 children [ %s ] name "aftershock_block" boundingObject Box { size 0.6 0.7 0.5 } }\n'
                 % box((0.45, 0.33, 0.24), (0.6, 0.7, 0.5)))
    extra.append('Robot { name "DIRECTOR" controller "disaster_director" supervisor TRUE children [ Speaker { name "speaker" } ] }\n')
    w += "\n" + serpent(2.75, 1.75) + aero(2.0, 2.35) + "".join(extra)
    w = w.replace('  coordinateSystem "ENU"\n}', '  coordinateSystem "ENU"\n  contactProperties [\n    ContactProperties { material1 "skid" coulombFriction [ 0.02 ] }\n  ]\n}')
    w = w.replace('DEF TERRA', 'DEF TERRA', 1)
    return w


def main():
    with open(OUT, "w", encoding="utf-8", newline="\n") as f:
        f.write(build())
    print("wrote", OUT)


if __name__ == "__main__":
    main()
