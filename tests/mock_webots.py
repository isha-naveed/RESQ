"""Minimal stand-in for Webots' `controller` module, only to unit-test controller LOGIC offline.
Not a physics simulation and NOT evidence that anything works inside Webots."""
import math
import sys
import types

sys.path.insert(0, ".")
from controllers.terra_sensor_check import terra_sensor_check as tsc  # noqa: E402  (pure functions)

INF = float("inf")


class _Dev:
    def __init__(self):
        self.v = 0.0

    def setPosition(self, x): pass
    def setVelocity(self, v): self.v = v
    def enable(self, dt): pass


def make_module(gt, convention, start=(1.25, 1.25, 0.0), gps_bias=0.0, compass_swap=False):
    f = tsc.CONVENTIONS[convention]

    class Supervisor:
        def __init__(self):
            self.t = 0.0
            self.x, self.y, self.yaw = start
            self.dev = {"left motor": _Dev(), "right motor": _Dev()}

        def getBasicTimeStep(self): return 32.0
        def getTime(self): return self.t
        def getSelf(self): return self
        def getPosition(self): return [self.x, self.y, 0.0]
        def getOrientation(self):
            c, s = math.cos(self.yaw), math.sin(self.yaw)
            return [c, -s, 0, s, c, 0, 0, 0, 1]

        def getDevice(self, n):
            if n in self.dev:
                return self.dev[n]
            sim = self
            if n == "gps":
                d = _Dev(); d.getValues = lambda: [sim.x + gps_bias, sim.y, 0.09]; self.dev[n] = d
            elif n == "compass":
                def vals():
                    nx, ny = math.sin(sim.yaw), math.cos(sim.yaw)      # north (0,1) in the robot frame
                    return [ny, nx, 0.0] if compass_swap else [nx, ny, 0.0]
                d = _Dev(); d.getValues = vals; self.dev[n] = d
            elif n == "lidar":
                d = _Dev()
                d.getFov = lambda: 6.28318
                d.getHorizontalResolution = lambda: 90
                d.getMinRange = lambda: 0.05
                d.getMaxRange = lambda: 6.0
                d.getRangeImage = lambda: [tsc.expected_range(gt, sim.x, sim.y, sim.yaw + f(i, 6.28318, 90), 6.0)
                                           for i in range(90)]
                self.dev[n] = d
            return self.dev[n]

        def step(self, dt):
            if self.t > 120:
                return -1
            l, r = self.dev["left motor"].v, self.dev["right motor"].v
            h = dt / 1000.0
            v, w = (l + r) / 2, (r - l) / 0.079
            self.x += v * math.cos(self.yaw) * h
            self.y += v * math.sin(self.yaw) * h
            self.yaw += w * h
            self.t += h
            return 0

    m = types.ModuleType("controller")
    m.Supervisor = Supervisor
    return m
