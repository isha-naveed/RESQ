"""RESQ robot controller: ONE codebase for all robots (this release: TERRA, Surveyor SRV-1).

Pure Python standard library (works with whatever python.exe Webots starts, no numpy needed).
Pose = GPS + Compass (verified in Webots, no SLAM). Sensing = Lidar (verified).
Talks to the mission server over HTTP from a background thread, so the control loop never blocks.

Server not running? The robot simply stays still and keeps retrying. Start the server first:
    uvicorn server.app:app --port 8000        (from D:\\RESQ, venv active)
Override the address with the environment variable RESQ_SERVER.
"""
import json
import math
import os
import sys
import threading
import time
import urllib.request

# Keep in sync with resq/schema.py TERRA_LIVE (a test checks this).
ROBOTS = {
    "TERRA": dict(radius=0.12, lidar_range=6.0, cruise=0.40, wheel_base=0.104, max_omega=1.5,
                  turn_gain=2.5, turn_in_place=0.35, arrive=0.20, waypoint=0.15, guard=0.10,
                  guard_half_width=0.09, stall_seconds=20.0, scan_period=0.5, backoff_seconds=0.8, backoff_speed=0.12, rear_guard=0.15),
    "SERPENT": dict(radius=0.10, lidar_range=4.0, cruise=0.35, wheel_base=0.10, max_omega=1.5,
                    turn_gain=2.5, turn_in_place=0.30, arrive=0.12, waypoint=0.08, guard=0.11,
                    guard_half_width=0.065, wheel_radius=0.025, stall_seconds=20.0, scan_period=0.5, backoff_seconds=0.6, backoff_speed=0.08, rear_guard=0.14),
}
INF = float("inf")
CAM_FORWARD = 0.06      # camera mount, metres ahead of the robot centre


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def ray_angle(i, n, fov):
    """Verified in Webots: centre-based, index 0 = left (counter-clockwise positive)."""
    return fov / 2 - (i + 0.5) * fov / n


def front_clearance(ranges, fov, half_width, direction=1):
    """Distance to the nearest obstacle inside the swept corridor straight ahead (direction=1) or
    behind (direction=-1): |lateral offset| < half_width. Robot half-width is ~0.04 m; 0.09 includes margin."""
    best = INF
    n = len(ranges)
    for i, r in enumerate(ranges):
        if r is None or r != r:
            continue
        a = ray_angle(i, n, fov)
        fwd, lat = direction * r * math.cos(a), r * math.sin(a)
        if fwd > 0 and abs(lat) < half_width and fwd < best:
            best = fwd
    return best


class Navigator:
    """Waypoint follower for a differential-drive (tracked) robot. No Webots dependency."""

    def __init__(self, cfg):
        self.c = cfg
        self.cmd_id = 0
        self.path = []
        self.status = "IDLE"
        self.face = None
        self._prog_pose = None
        self._prog_t = 0.0
        self._backoff_until = -1.0

    def set_command(self, cmd, t=0.0):
        if not cmd or int(cmd.get("cmd_id", 0)) <= self.cmd_id:
            return False
        self.cmd_id = int(cmd["cmd_id"])
        if cmd.get("task") == "GOTO" and cmd.get("path"):
            self.path = [tuple(p) for p in cmd["path"]]
            self.status = "FOLLOWING"
        else:
            self.path = []
            self.status = "IDLE"
        self.face = tuple(cmd["goal"]) if cmd.get("task") == "FACE" else None
        if self.face:
            self.status = "FACING"
        self._prog_pose, self._prog_t = None, t
        self._backoff_until = -1.0
        return True

    def update(self, t, pose, front, rear=INF):
        """Returns (left_speed, right_speed) in m/s for the two tracks; updates self.status.
        On a collision-guard stop the robot backs off ~10 cm (if the way behind is clear) so the
        server can re-plan from a pose that is not hugging the obstacle."""
        c = self.c
        if t < self._backoff_until:
            if rear > c["rear_guard"]:
                return -c["backoff_speed"], -c["backoff_speed"]
            self._backoff_until = -1.0
        if self.face:                      # turn on the spot to look at a victim
            x, y, yaw = pose
            err = wrap(math.atan2(self.face[1] - y, self.face[0] - x) - yaw)
            self.status = "FACING"
            if abs(err) < 0.08:
                return 0.0, 0.0
            omega = max(-c["max_omega"], min(c["max_omega"], c["turn_gain"] * err))
            return -omega * c["wheel_base"] / 2.0, omega * c["wheel_base"] / 2.0
        if self.status != "FOLLOWING" or not self.path:
            return 0.0, 0.0
        x, y, yaw = pose
        # stall watchdog (wheels turning but not getting anywhere)
        if self._prog_pose is None or math.hypot(x - self._prog_pose[0], y - self._prog_pose[1]) > 0.08:
            self._prog_pose, self._prog_t = (x, y), t
        elif t - self._prog_t > c["stall_seconds"]:
            self.status = "BLOCKED"
            return 0.0, 0.0
        # pop reached waypoints
        while self.path:
            tx, ty = self.path[0]
            tol = c["arrive"] if len(self.path) == 1 else c["waypoint"]
            if math.hypot(tx - x, ty - y) < tol:
                self.path.pop(0)
            else:
                break
        if not self.path:
            self.status = "ARRIVED"
            return 0.0, 0.0
        tx, ty = self.path[0]
        err = wrap(math.atan2(ty - y, tx - x) - yaw)
        moving_forward = abs(err) < c["turn_in_place"]
        if moving_forward and front < c["guard"]:
            self.status = "BLOCKED"
            self._backoff_until = t + c["backoff_seconds"]
            return 0.0, 0.0
        omega = max(-c["max_omega"], min(c["max_omega"], c["turn_gain"] * err))
        v = 0.0 if not moving_forward else c["cruise"] * (1.0 - 0.5 * abs(err) / c["turn_in_place"])
        half = c["wheel_base"] / 2.0
        return v - omega * half, v + omega * half


class Link:
    """Newest-only mailbox to the server. threaded=True: POST in a daemon thread (Webots);
    threaded=False: POST inline (unit/integration tests)."""

    def __init__(self, url, threaded=True, log=print):
        self.url, self.threaded, self.log = url.rstrip("/"), threaded, log
        self.cmd, self.ok, self._box = None, False, None
        self._lock, self._evt = threading.Lock(), threading.Event()
        self._last_err = 0.0
        if threaded:
            threading.Thread(target=self._worker, daemon=True).start()

    def send(self, payload):
        if self.threaded:
            with self._lock:
                self._box = payload
            self._evt.set()
        else:
            self._post(payload)

    def poll(self):
        with self._lock:
            c, self.cmd = self.cmd, None
        return c

    def _worker(self):
        while True:
            self._evt.wait()
            self._evt.clear()
            with self._lock:
                p, self._box = self._box, None
            if p is not None:
                self._post(p)

    def _post(self, payload):
        try:
            req = urllib.request.Request(self.url + "/robot/update", data=json.dumps(payload).encode(),
                                         headers={"Content-Type": "application/json"})
            with urllib.request.urlopen(req, timeout=3) as resp:
                cmd = json.loads(resp.read().decode())
            with self._lock:
                self.cmd = cmd
            if not self.ok:
                self.log("[%s] connected to mission server %s" % (payload.get("robot"), self.url))
            self.ok = True
        except Exception as e:  # server down / busy: keep running, retry with the next scan
            if self.ok or time.time() - self._last_err > 10:
                self.log("[%s] mission server not reachable (%s) - waiting. Start it with: "
                         "uvicorn server.app:app --port 8000" % (payload.get("robot"), e))
                self._last_err = time.time()
            self.ok = False


def open_camera(robot, dt):
    """Camera with Webots object recognition (simulator-provided, NOT a trained model)."""
    try:
        cam = robot.getDevice("rcam")
    except KeyError:
        return None
    if cam is None:
        return None
    cam.enable(dt * 8)
    cam.recognitionEnable(dt * 8)
    return cam


def seen_victims(cam, pose):
    """World (x, y) of recognised victims. Camera frame: x forward, y left, z up."""
    out = []
    if cam is None:
        return out
    x, y, yaw = pose
    for obj in cam.getRecognitionObjects():
        if obj.getModel() != "victim":
            continue
        p = obj.getPosition()
        fx, fy = p[0] + CAM_FORWARD, p[1]
        out.append([round(x + fx * math.cos(yaw) - fy * math.sin(yaw), 3),
                    round(y + fx * math.sin(yaw) + fy * math.cos(yaw), 3)])
    return out


def run(robot, url=None, threaded=True, max_time=None, log=print):
    name = robot.getName()
    cfg = ROBOTS[name]
    dt = int(robot.getBasicTimeStep())
    left, right = robot.getDevice("left motor"), robot.getDevice("right motor")
    for m in (left, right):
        m.setPosition(float("inf"))
        m.setVelocity(0.0)
    gps, compass, lidar = robot.getDevice("gps"), robot.getDevice("compass"), robot.getDevice("lidar")
    for d in (gps, compass, lidar):
        d.enable(dt)
    fov, n_beams = lidar.getFov(), lidar.getHorizontalResolution()
    cam = open_camera(robot, dt)
    gated = "gated" in sys.argv[1:]
    link = Link(url or os.environ.get("RESQ_SERVER", "http://127.0.0.1:8000"), threaded, log)
    nav = Navigator(cfg)
    next_scan, next_print, front, rear = 0.0, 5.0, INF, INF
    log("[%s] controller started: dt=%d ms, lidar %d beams, cruise %.2f m/s" % (name, dt, n_beams, cfg["cruise"]))

    while robot.step(dt) != -1:
        t = robot.getTime()
        g, c = gps.getValues(), compass.getValues()
        if not all(math.isfinite(v) for v in (g[0], g[1], c[0], c[1])):
            continue                                     # sensors not ready yet
        pose = (g[0], g[1], math.atan2(c[0], c[1]))      # yaw: 0 = +x, + = left (verified)
        raw = list(lidar.getRangeImage())                # every step: the collision guard must be fresh
        ranges = [None if (r != r or r == INF or r < 0.05) else round(r, 3) for r in raw]
        front = front_clearance(ranges, fov, cfg["guard_half_width"])
        rear = front_clearance(ranges, fov, cfg["guard_half_width"], -1)
        if t >= next_scan:
            next_scan = t + cfg["scan_period"]
            link.send({"robot": name, "t": round(t, 3), "pose": [round(v, 4) for v in pose],
                       "fov": fov, "ranges": ranges, "max_range": cfg["lidar_range"],
                       "status": nav.status, "cmd_id": nav.cmd_id,
                       "detections": seen_victims(cam, pose), "gated": gated})
        cmd = link.poll()
        if cmd:
            nav.set_command(cmd, t)
        vl, vr = nav.update(t, pose, front, rear)
        k = cfg.get("wheel_radius")          # wheeled robots take rad/s; the Surveyor tracks take m/s
        left.setVelocity(vl / k if k else vl)
        right.setVelocity(vr / k if k else vr)
        if t >= next_print:
            next_print = t + 10.0
            log("[%s] t=%.0fs pose=(%.2f, %.2f, %+.0f deg) %s cmd#%d path=%d server=%s" % (
                name, t, pose[0], pose[1], math.degrees(pose[2]), nav.status, nav.cmd_id,
                len(nav.path), "ok" if link.ok else "DOWN"))
        if max_time is not None and t >= max_time:
            break
    left.setVelocity(0.0)
    right.setVelocity(0.0)


if __name__ == "__main__":
    from controller import Robot  # only available inside Webots
    run(Robot())
