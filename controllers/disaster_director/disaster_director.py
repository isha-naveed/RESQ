"""Disaster Director: STAGED effects (scripted animation, not structural physics).

Timeline (simulation seconds): calm -> alarm -> earthquake + collapse -> robots released
-> one aftershock that drops a REAL obstacle (robots only learn about it through lidar)
-> completion banner, triggered by the mission server's actual state.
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
ALARM_T, QUAKE_T, COLLAPSE_T, RELEASE_T, END_T = 3.0, 5.0, 7.0, 11.0, 12.0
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


# camera presets: key -> (eye, target)
VIEWS = {"1": ((10.0, -23.0, 17.0), (10.0, 6.5, 0.0)),     # city exterior
         "2": ((27.0, -9.0, 17.0), (10.0, 6.0, 0.0)),      # isometric
         "3": ((10.0, -6.5, 12.5), (10.0, 5.8, 0.0)),      # interior cutaway
         "4": ((10.0, 5.99, 27.0), (10.0, 6.0, 0.0))}      # top-down
FOLLOW = {"5": "TERRA", "6": "SERPENT", "7": "AERO"}


def look_at(eye, target):
    """Viewpoint orientation (ENU: the camera looks along its +x axis, z up)."""
    dx, dy, dz = (target[i] - eye[i] for i in range(3))
    yaw, pitch = math.atan2(dy, dx), math.atan2(-dz, math.hypot(dx, dy))
    cy, sy, cp, sp = math.cos(yaw / 2), math.sin(yaw / 2), math.cos(pitch / 2), math.sin(pitch / 2)
    qw, qx, qy, qz = cy * cp, -sy * sp, cy * sp, sy * cp
    n = math.sqrt(qx * qx + qy * qy + qz * qz)
    return [qx / n, qy / n, qz / n, 2 * math.acos(max(-1.0, min(1.0, qw)))] if n > 1e-9 else [0, 0, 1, 0]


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

    rubble = [(n.getField("translation"), n.getField("translation").getSFVec3f()) for n in nodes("RUB")]
    slabs = [(n, n.getField("translation").getSFVec3f()) for n in nodes("SLAB")]
    alarms = [n.getField("on") for n in nodes("ALARM")]
    robots = [sup.getFromDef(k) for k in ("TERRA", "SERPENT")]
    block = sup.getFromDef("AFTERSHOCK").getField("translation")
    view = None
    for i in range(sup.getRoot().getField("children").getCount()):
        n = sup.getRoot().getField("children").getMFNode(i)
        if n.getTypeName() == "Viewpoint":
            view = n.getField("position")
            facing = n.getField("orientation")
    home = view.getSFVec3f()
    city = sup.getFromDef("SMOKE_0") is not None          # resq_city.wbt has camera presets
    smoke = [(n.getField("translation"), n.getField("translation").getSFVec3f()) for n in nodes("SMOKE")]
    keys = sup.getKeyboard()
    keys.enable(dt)
    follow = None

    def show(key):
        nonlocal home, follow
        follow = FOLLOW.get(key)
        if key in VIEWS:
            eye, target = VIEWS[key]
            home = list(eye)
            view.setSFVec3f(home)
            facing.setSFRotation(look_at(eye, target))

    if city:
        show("1")

    for f, p in rubble:                                  # calm: the rubble does not exist yet
        f.setSFVec3f([p[0], p[1], p[2] - 3.0])
    for n, p in slabs:                                   # ...and the structure is standing
        n.getField("translation").setSFVec3f([p[0], p[1], 1.1])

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

    banner("RESQ  |  Building normal", 0x66FF99)
    phase, status, last_poll = 0, {}, 0.0
    release_at, shock_t = None, None

    def poll():
        s = call("/state")
        if s:
            status.update(s)

    while sup.step(dt) != -1:
        t = sup.getTime()
        k = keys.getKey()
        while k > 0:
            if city and 0 < k < 128:
                show(chr(k))
            k = keys.getKey()
        if follow:
            node = sup.getFromDef(follow)
            x, y, z = node.getPosition()
            eye = (x, y - 1.25, z + 1.15)
            view.setSFVec3f(list(eye))
            facing.setSFRotation(look_at(eye, (x, y, z)))
        if phase >= 1:                                   # staged smoke columns
            for i, (f, p) in enumerate(smoke):
                a = ((t * 0.22 + (i % 5) / 5.0) % 1.0)
                f.setSFVec3f([p[0] + 0.5 * a * a + 0.08 * math.sin(t + i), p[1], 0.7 + 3.0 * a])
        if phase == 0 and t >= ALARM_T:
            phase = 1
            banner("EARTHQUAKE DETECTED", 0xFF3322)
            call("/mission/alert", {"text": "EARTHQUAKE DETECTED"})
            if city:
                show("2")
            sound("Warning. Earthquake detected.")
        if phase >= 1:
            period = 0.4 if release_at is None else 1.2
            for f in alarms:
                on = (t % period) < period / 2
                if f.getSFBool() != on:
                    f.setSFBool(on)
        if QUAKE_T <= t < END_T and not follow:
            a = 0.12 * math.sin(math.pi * (t - QUAKE_T) / (END_T - QUAKE_T))
            view.setSFVec3f([home[0] + rng.uniform(-a, a), home[1] + rng.uniform(-a, a), home[2] + rng.uniform(-a, a)])
        if phase == 1 and COLLAPSE_T <= t:
            k = min(1.0, (t - COLLAPSE_T) / (RELEASE_T - COLLAPSE_T - 0.5))
            ease = k * k
            for i, (n, p) in enumerate(slabs):
                ang = ease * 1.45
                n.getField("translation").setSFVec3f([p[0], p[1], 1.1 - ease * 1.0] if k < 1 else [p[0], p[1], -5])
                rot = n.getField("rotation")
                rot.setSFRotation([1 if i % 2 else 0, 0 if i % 2 else 1, 0, ang if i % 3 else -ang])
            for f, p in rubble:
                f.setSFVec3f([p[0], p[1], p[2] - 3.0 * (1.0 - min(1.0, k * 1.2))])
        if phase == 1 and t >= RELEASE_T:
            phase, release_at = 2, t
            view.setSFVec3f(home)
            for f, p in rubble:
                f.setSFVec3f(p)
            call("/mission/start", {})
            banner("Rescue robots deploying: TERRA, SERPENT, AERO" + ("  | keys 1-7" if city else ""), 0xFFCC33)
            if city:
                show("3")
            sound("Rescue robots deploying.")
        if phase == 2 and shock_t is None and t >= release_at + AFTERSHOCK_AFTER:
            bx, by, _ = block.getSFVec3f()
            if all(math.hypot(r.getPosition()[0] - bx, r.getPosition()[1] - by) > 1.5 for r in robots if r):
                shock_t = t
                block.setSFVec3f([bx, by, 0.25])
                banner("AFTERSHOCK: new debris in the main corridor", 0xFF7722)
                call("/mission/alert", {"text": "AFTERSHOCK: debris in the main corridor"})
                sound("Aftershock. Path blocked.")
        if shock_t is not None and not follow and t - shock_t < 2.0:
            view.setSFVec3f([home[0] + rng.uniform(-.07, .07), home[1] + rng.uniform(-.07, .07), home[2]])
        elif shock_t is not None and not follow and view.getSFVec3f() != home and t - shock_t < 2.2:
            view.setSFVec3f(home)
        if phase == 2 and time.time() - last_poll > 1.0:
            last_poll = time.time()
            threading.Thread(target=poll, daemon=True).start()
        if phase == 2 and status.get("complete") and status.get("started"):
            phase = 3
            v = status.get("victims", [])
            ok = sum(x["state"] in ("CONFIRMED", "RESCUE_SENT") for x in v)
            banner("MISSION COMPLETE: coverage %.0f%%, victims confirmed %d/%d"
                   % (status["coverage"] * 100, ok, len(v)), 0x66FF99)
            sound("Mission complete.")


if __name__ == "__main__":
    main()
