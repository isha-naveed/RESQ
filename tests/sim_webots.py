"""Kinematic stand-in for the Webots `Robot` API, driven by the ground-truth floor plan.

Used ONLY to test controller + server + planner integration offline. It is not Webots physics:
no tracks, slip or contact dynamics. It does implement what the real controller relies on:
differential-drive kinematics (calibrated wheel base from the Webots turn test), a 90-beam
centre-based lidar (index 0 = left, as verified in Webots) and collision blocking.
"""
import math

import numpy as np

from resq.floorplan import load
from resq.offline_sim import RES, raycast

INF = float("inf")


class _Motor:
    def __init__(self):
        self.v = 0.0

    def setPosition(self, p): pass
    def setVelocity(self, v): self.v = max(-0.5, min(0.5, v))


class _Dev:
    def __init__(self, fn=None):
        self.fn = fn

    def enable(self, dt): pass
    def getValues(self): return self.fn()


class SimRobot:
    WHEEL_BASE = 0.104
    RADIUS = 0.07          # physical half-size of the Surveyor

    def __init__(self, plan_path="floorplans/resq_v0.txt", name="TERRA", spawn=None, dt_ms=32, n=90, rng_max=6.0):
        plan = load(plan_path)
        self.occ, _w, self.free = plan.fine(RES)            # ground obstacles (walls + rubble)
        self.name, self.dt, self.n, self.rmax = name, dt_ms, n, rng_max
        sx, sy = spawn or plan.spawn_points(1)[0]
        self.x, self.y, self.yaw, self.t = sx, sy, 0.0, 0.0
        self.collisions, self.path_len = 0, 0.0
        self.mL, self.mR = _Motor(), _Motor()
        self.fov = 6.28318
        self.dev = {"left motor": self.mL, "right motor": self.mR,
                    "gps": _Dev(lambda: [self.x, self.y, 0.09]),
                    "compass": _Dev(lambda: [math.sin(self.yaw), math.cos(self.yaw), 0.0])}
        lid = _Dev()
        lid.getFov = lambda: self.fov
        lid.getHorizontalResolution = lambda: self.n
        lid.getRangeImage = self._scan
        self.dev["lidar"] = lid

    # --- Webots-like API
    def getName(self): return self.name
    def getBasicTimeStep(self): return float(self.dt)
    def getTime(self): return self.t
    def getDevice(self, n): return self.dev[n]

    def _scan(self):
        a = self.fov / 2 - (np.arange(self.n) + 0.5) * self.fov / self.n
        r = raycast(self.occ, (self.x, self.y, self.yaw), a, self.rmax)
        return [float("inf") if v < 0.05 else float(v) for v in r]

    def _hits(self, x, y):
        for k in range(8):
            px, py = x + self.RADIUS * math.cos(k * math.pi / 4), y + self.RADIUS * math.sin(k * math.pi / 4)
            ix, iy = int(px // RES), int(py // RES)
            if not (0 <= ix < self.occ.shape[1] and 0 <= iy < self.occ.shape[0]) or self.occ[iy, ix]:
                return True
        return False

    def step(self, dt_ms):
        h = dt_ms / 1000.0
        v, w = (self.mL.v + self.mR.v) / 2, (self.mR.v - self.mL.v) / self.WHEEL_BASE
        self.yaw = (self.yaw + w * h + math.pi) % (2 * math.pi) - math.pi
        nx, ny = self.x + v * math.cos(self.yaw) * h, self.y + v * math.sin(self.yaw) * h
        if self._hits(nx, ny):
            self.collisions += 1
        else:
            self.path_len += math.hypot(nx - self.x, ny - self.y)
            self.x, self.y = nx, ny
        self.t += h
        return 0
