"""Quake Director: the earthquake is SCRIPTED animation (not structural simulation).
intact building -> P-wave tremor -> main shock (walls, windows, roof, people fall) -> dust -> robots
deployed -> one aftershock that drops a REAL obstacle -> banners driven by the mission server's state.
"""
import json
import math
import os
import random
import struct
import tempfile
import threading
import time
import urllib.request
import wave

from controller import Supervisor

URL = os.environ.get("RESQ_SERVER", "http://127.0.0.1:8000").rstrip("/")
# simulation seconds: intact street view, intact interior, tremor, main shock, dust settles, deployment
INSIDE_T, TREMOR_T, SHOCK_T, STILL_T, RELEASE_T = 4.0, 8.0, 11.0, 19.0, 25.0
AFTERSHOCK_AFTER = 40.0


def call(path, body=None):
    try:
        data = None if body is None else json.dumps(body).encode()
        req = urllib.request.Request(URL + path, data=data, headers={"Content-Type": "application/json"})
        with urllib.request.urlopen(req, timeout=2) as r:
            return json.loads(r.read().decode())
    except Exception as e:
        print("[DIRECTOR] server call %s failed: %s" % (path, e))
        return None


def make_siren():
    path = os.path.join(tempfile.gettempdir(), "resq_siren.wav")
    rate, phase, frames = 22050, 0.0, bytearray()
    for i in range(rate * 6):
        f = 650 + 350 * (0.5 - 0.5 * math.cos(2 * math.pi * i / (rate * 1.5)))
        phase += 2 * math.pi * f / rate
        frames += struct.pack("<h", int(9000 * math.sin(phase)))
    with wave.open(path, "wb") as w:
        w.setnchannels(1)
        w.setsampwidth(2)
        w.setframerate(rate)
        w.writeframes(bytes(frames))
    return path


VIEWS = {"1": ((10.0, -25.0, 13.0), (10.0, 5.0, 1.0)),     # street view
         "2": ((28.0, -10.0, 17.0), (10.0, 6.0, 0.0)),     # isometric
         "3": ((10.0, -7.0, 13.0), (10.0, 5.6, 0.0)),      # cutaway
         "4": ((10.0, 5.99, 28.0), (10.0, 6.0, 0.0))}      # top-down
FOLLOW = {"5": "TERRA", "6": "SERPENT", "7": "AERO"}
BASE = {"TERRA": (1.25, 1.75), "SERPENT": (2.75, 1.75)}


def look_at(eye, target):
    dx, dy, dz = (target[i] - eye[i] for i in range(3))
    yaw, pitch = math.atan2(dy, dx), math.atan2(-dz, math.hypot(dx, dy))
    cy, sy, cp, sp = math.cos(yaw / 2), math.sin(yaw / 2), math.cos(pitch / 2), math.sin(pitch / 2)
    qw, qx, qy, qz = cy * cp, -sy * sp, cy * sp, sy * cp
    n = math.sqrt(qx * qx + qy * qy + qz * qz)
    return [qx / n, qy / n, qz / n, 2 * math.acos(max(-1.0, min(1.0, qw)))] if n > 1e-9 else [0, 0, 1, 0]


def clamp(v):
    return max(0.0, min(1.0, v))


class Piece:
    """One falling thing: starts at its built pose, falls under 'gravity' to a resting pose."""

    def __init__(self, node, t0, dur, end, axis, angle):
        self.tr, self.rot = node.getField("translation"), node.getField("rotation")
        self.p0 = self.tr.getSFVec3f()
        self.t0, self.dur, self.end, self.axis, self.angle = t0, dur, end, axis, angle
        self.done = False

    def step(self, t):
        if self.done or t < self.t0:
            return
        k = clamp((t - self.t0) / self.dur)
        g = k * k
        bounce = 0.07 * math.sin((k - 0.82) / 0.18 * math.pi) if k > 0.82 else 0.0
        self.tr.setSFVec3f([self.p0[0] + (self.end[0] - self.p0[0]) * k, self.p0[1] + (self.end[1] - self.p0[1]) * k,
                            self.p0[2] + (self.end[2] - self.p0[2]) * g + max(0.0, bounce)])
        self.rot.setSFRotation([*self.axis, self.angle * g])
        self.done = k >= 1.0


def main():
    sup = Supervisor()
    dt = int(sup.getBasicTimeStep())
    rng = random.Random(3)
    call("/mission/reset", {"plan": "floorplans/resq_demo.txt"})

    def nodes(prefix):
        out, i = [], 0
        while True:
            n = sup.getFromDef("%s_%d" % (prefix, i))
            if n is None:
                return out
            out.append(n)
            i += 1

    root = sup.getRoot().getField("children")
    view = facing = None
    for i in range(root.getCount()):
        n = root.getMFNode(i)
        if n.getTypeName() == "Viewpoint":
            view, facing = n.getField("position"), n.getField("orientation")
    keys = sup.getKeyboard()
    keys.enable(dt)
    home, follow = list(VIEWS["1"][0]), None

    def camera(eye, target):
        nonlocal home
        home = list(eye)
        view.setSFVec3f(home)
        facing.setSFRotation(look_at(eye, target))

    def show(key):
        nonlocal follow
        follow = FOLLOW.get(key)
        if key in VIEWS:
            camera(*VIEWS[key])

    # ---- what falls, and where it comes to rest
    pieces = []
    for i, n in enumerate(nodes("ROOF")):
        x, y, z = n.getField("translation").getSFVec3f()
        axis = (1, 0, 0) if i % 2 else (0, 1, 0)
        t0 = SHOCK_T + 1.6 + rng.uniform(0, 4.0)
        if i in (9, 14, 27):                               # bridge the wall stumps: pancake voids
            pieces.append(Piece(n, t0, 0.9, (x, y + rng.uniform(-.2, .2), 0.98), axis, rng.choice((-1, 1)) * 0.09))
        else:                                              # shatter down; only a sliver stays on the floor
            flat = -0.045 if i % 4 == 0 else -0.6
            pieces.append(Piece(n, t0, rng.uniform(0.7, 1.0), (x + rng.uniform(-.5, .5), y + rng.uniform(-.4, .4), flat),
                                axis, rng.choice((-1, 1)) * rng.uniform(0.02, 0.06)))
    for i, n in enumerate(nodes("UP")):
        x, y, z = n.getField("translation").getSFVec3f()
        out_x = -1 if x < 0.5 else 1 if x > 19.5 else 0
        out_y = -1 if y < 0.5 else 1 if y > 11.5 else 0
        pieces.append(Piece(n, SHOCK_T + 0.5 + rng.uniform(0, 4.5), rng.uniform(0.8, 1.2),
                            (x + out_x * 0.7, y + out_y * 0.7, -2.6), (out_y or (i % 2), -out_x or ((i + 1) % 2), 0),
                            rng.uniform(0.5, 0.9) * (1 if out_x or out_y else rng.choice((-1, 1)))))
    for i, n in enumerate(nodes("KEEP")):                  # ruined facade left standing, leaning
        x, y, z = n.getField("translation").getSFVec3f()
        pieces.append(Piece(n, SHOCK_T + 2 + rng.uniform(0, 2), 2.0, (x, y, -rng.uniform(0.1, 0.8)), (1, 0, 0) if y > 11 else (0, 1, 0),
                            rng.uniform(-0.05, 0.05)))

    rubble = [(n.getField("translation"), n.getField("translation").getSFVec3f(), SHOCK_T + 2.0 + rng.uniform(0, 4.0)) for n in nodes("RUB")]
    covers = [(n.getField("translation"), n.getField("translation").getSFVec3f(), SHOCK_T + 4.0 + 0.5 * i) for i, n in enumerate(nodes("TRAP"))]
    chips = [(n.getField("translation"), n.getField("translation").getSFVec3f()) for n in nodes("CHIP")]
    outside = [(n.getField("translation"), n.getField("translation").getSFVec3f(), SHOCK_T + 1 + rng.uniform(0, 5)) for n in nodes("FALL")]
    cracks = [n.getField("translation") for n in nodes("CRACK")]
    litter = [n.getField("translation") for n in nodes("LITTER") + nodes("HIDE")]
    loose = [(n.getField("translation"), n.getField("translation").getSFVec3f()) for n in nodes("FURN") + nodes("CHAIR")]
    chairs = [(n, n.getField("rotation").getSFRotation()) for n in nodes("CHAIR")]
    alarms = [n.getField("on") for n in nodes("ALARM")]
    dust = sup.getFromDef("DUST").getField("visibilityRange")
    robots = {k: sup.getFromDef(k) for k in BASE}
    block = sup.getFromDef("AFTERSHOCK").getField("translation")

    people = []                    # (customData field, fall time)
    for i in range(1, 9):
        n = sup.getFromDef("VICTIM_%d" % i)
        if n is None:
            break
        people.append((n.getField("customData"), SHOCK_T + 0.4 + 0.6 * i))

    def pose_all(mode):
        """victim_pose does the standing / falling animation (scripted)."""
        for data, _ in people:
            data.setSFString(mode)

    pose_all("standing")                                   # before the quake everyone is standing
    for f, p, _ in rubble + covers + outside:              # nothing is broken yet
        f.setSFVec3f([p[0], p[1], -6.0])
    for f in litter:
        f.setSFVec3f([0, 0, -6.0])

    def banner(text, color=0xFFFFFF):
        sup.setLabel(0, text, 0.02, 0.02, 0.065, color, 0.0, "Arial")
        print("[DIRECTOR]", text)

    speaker = sup.getDevice("speaker")

    def sound(say):
        try:
            speaker.playSound(speaker, speaker, make_siren(), 0.7, 1.0, 0.0, False)
            speaker.speak(say, 1.0)
        except Exception as e:
            print("[DIRECTOR] audio unavailable:", e)

    show("1")
    banner("An ordinary morning. 4 people are inside the building.", 0x66FF99)
    done_steps, status, last_poll, shock_t, last_status = set(), {}, 0.0, None, None

    def once(name, when, t):
        if t >= when and name not in done_steps:
            done_steps.add(name)
            return True
        return False

    def poll():
        s = call("/state")
        if s:
            status.update(s)

    while sup.step(dt) != -1:
        t = sup.getTime()
        k = keys.getKey()
        while k > 0:
            if 0 < k < 128:
                show(chr(k))
            k = keys.getKey()
        if once("inside", INSIDE_T, t):
            x, y, _ = sup.getFromDef("VICTIM_1").getPosition()      # a person, before anything happens
            camera((x - 2.6, y + 1.9, 1.75), (x, y, 0.8))
        if once("tremor", TREMOR_T, t):
            show("1")
            banner("Tremor detected...", 0xFFCC33)
            for f in cracks[:2]:
                f.setSFVec3f([0, 0, 0])
        if once("shock", SHOCK_T, t):
            banner("MAJOR EARTHQUAKE", 0xFF3322)
            sound("Earthquake. Earthquake.")
            call("/mission/alert", {"text": "MAJOR EARTHQUAKE: building collapsing"})
        for i, f in enumerate(cracks):
            once_key = "crack%d" % i
            if once(once_key, SHOCK_T + 0.3 * i, t):
                f.setSFVec3f([0, 0, 0])
        if once("fallen", SHOCK_T + 4.0, t):                  # cracked wall sections have now fallen
            for f in cracks:
                f.setSFVec3f([0, 0, -9])
            for f in litter:
                f.setSFVec3f([0, 0, 0])
        if once("cutaway", SHOCK_T + 3.5, t):
            show("2")

        quake = 0.035 if TREMOR_T <= t < SHOCK_T else 0.0
        if SHOCK_T <= t < STILL_T:
            quake = 0.24 * math.sin(math.pi * clamp((t - SHOCK_T) / (STILL_T - SHOCK_T)) * 0.85 + 0.25)
        if shock_t is not None and t - shock_t < 2.0:
            quake = 0.08
        if not follow:
            if quake:
                view.setSFVec3f([home[0] + rng.uniform(-quake, quake), home[1] + rng.uniform(-quake, quake),
                                 home[2] + rng.uniform(-quake, quake) * 0.6])
            elif view.getSFVec3f() != home:
                view.setSFVec3f(home)
        else:
            x, y, z = sup.getFromDef(follow).getPosition()
            eye = (x, y - 1.3, z + 1.2)
            view.setSFVec3f(list(eye))
            facing.setSFRotation(look_at(eye, (x, y, z)))

        if TREMOR_T <= t < STILL_T + 0.2:
            for f, p in loose:                             # furniture rattles
                j = quake * 0.25
                f.setSFVec3f([p[0] + rng.uniform(-j, j), p[1] + rng.uniform(-j, j), p[2]] if t < STILL_T else p)
        if SHOCK_T <= t < STILL_T + 2:
            for piece in pieces:
                piece.step(t)
            for n, r0 in chairs[::2]:
                a = clamp((t - SHOCK_T - 2.0) / 0.7)
                if a > 0:
                    n.getField("rotation").setSFRotation([0, 1, 0, 1.5708 * a * a])
                    x, y, _ = n.getField("translation").getSFVec3f()
                    n.getField("translation").setSFVec3f([x, y, 0.22 * a * a])
            for data, when in people:
                if t >= when and data.getSFString() == "standing":
                    data.setSFString("fall")
            for f, p, t0 in rubble + covers + outside:     # debris comes down from above
                a = clamp((t - t0) / 0.8)
                if t >= t0:
                    f.setSFVec3f([p[0], p[1], p[2] + 2.3 * (1.0 - a * a)])
            for i, (f, p) in enumerate(chips):
                phase = (t - SHOCK_T) * 0.9 - i * 0.13
                if 0 <= phase and t < STILL_T:
                    a = phase % 1.0
                    f.setSFVec3f([p[0], p[1], 2.5 - 2.5 * a * a])
                else:
                    f.setSFVec3f([p[0], p[1], -6.0])
        # dust cloud: thickens during the collapse, then settles completely
        if SHOCK_T + 1.0 <= t < RELEASE_T:
            rise = clamp((t - SHOCK_T - 1.0) / 4.0)
            settle = clamp((t - STILL_T) / (RELEASE_T - STILL_T - 0.5))
            dust.setSFFloat(0.0 if settle >= 1.0 else 90.0 - 62.0 * rise + 160.0 * settle * settle)
        if once("settled", STILL_T, t):
            for f, p, _ in rubble + covers + outside:
                f.setSFVec3f(p)
            for piece in pieces:
                piece.step(t + 10)
            pose_all("lying")
            banner("The shaking stops. People are trapped.", 0xFFCC33)
        if t >= SHOCK_T:
            period = 0.4 if "deploy" not in done_steps else 1.2
            for f in alarms:
                on = (t % period) < period / 2
                if f.getSFBool() != on:
                    f.setSFBool(on)
        if once("deploy", RELEASE_T, t):
            dust.setSFFloat(0.0)
            for name, (bxp, byp) in BASE.items():
                node = robots[name]
                z = node.getField("translation").getSFVec3f()[2]
                node.getField("translation").setSFVec3f([bxp, byp, z])
                node.resetPhysics()
            show("3")
            call("/mission/start", {})
            banner("TERRA, SERPENT and AERO deployed  | keys 1-7", 0xFFCC33)
            sound("Rescue robots deploying.")
        if "deploy" in done_steps and shock_t is None and t >= RELEASE_T + AFTERSHOCK_AFTER:
            bxp, byp, _ = block.getSFVec3f()
            if all(math.hypot(r.getPosition()[0] - bxp, r.getPosition()[1] - byp) > 1.5 for r in robots.values()):
                shock_t = t
                block.setSFVec3f([bxp, byp, 0.25])
                banner("AFTERSHOCK: new debris in the main corridor", 0xFF7722)
                sound("Aftershock. Path blocked.")
                call("/mission/alert", {"text": "AFTERSHOCK: debris in the main corridor"})
        if "deploy" in done_steps and time.time() - last_poll > 1.0:
            last_poll = time.time()
            threading.Thread(target=poll, daemon=True).start()
        state = status.get("status")
        if "deploy" in done_steps and state != last_status:
            last_status = state
            got = sum(v["state"] == "RESCUED" for v in status.get("victims", []))
            total = status.get("expected", 0)
            if state == "COMPLETE":
                banner("MISSION COMPLETE: %d/%d rescued, coverage %.0f%%" % (got, total, status["coverage"] * 100), 0x66FF99)
                sound("Mission complete.")
            elif state == "INCOMPLETE":
                banner("MISSION INCOMPLETE: %d VICTIM(S) PENDING" % (total - got), 0xFF3322)


if __name__ == "__main__":
    main()
