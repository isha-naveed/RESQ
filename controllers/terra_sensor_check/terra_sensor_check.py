"""TERRA sensor verification (run ONCE, then it is not needed again).

Compares GPS, Compass and Lidar against Webots ground truth (supervisor) and against the
ground-truth floor plan (worlds/resq_v0_gt.json), at 3 poses: start, after turning ~+90 deg,
after driving ~0.4 m. Prints PASS/FAIL per sensor and which Lidar ray-angle convention matches.

Pure Python (no numpy) so it works with whatever python.exe Webots uses.
World frame ENU: x east, y north, z up. Robot frame: x forward, y left, z up. yaw 0 = facing +x.
"""
import json
import math
import os

INF = float("inf")
CONVENTIONS = {
    # name: function(i, fov, res) -> ray angle in the sensor frame (+ = left / counter-clockwise)
    "c1 centre, index0=left":      lambda i, fov, res: fov / 2 - (i + 0.5) * fov / res,
    "c2 edge,   index0=left":      lambda i, fov, res: fov / 2 - i * fov / res,
    "c3 edge/(res-1), index0=left": lambda i, fov, res: fov / 2 - i * fov / (res - 1),
    "c4 centre, index0=right":     lambda i, fov, res: -fov / 2 + (i + 0.5) * fov / res,
}
EXPECTED = "c1 centre, index0=left"
BLOCKING = (1, 2)  # wall, rubble: what a lidar at z=0.10 m sees (rubble base is 0.4 m high)


def wrap_deg(a):
    return (a + 180.0) % 360.0 - 180.0


def load_gt(path=None):
    if path is None:
        here = os.path.dirname(os.path.abspath(__file__))
        path = os.path.normpath(os.path.join(here, "..", "..", "worlds", "resq_v0_gt.json"))
    with open(path, "r") as f:
        return json.load(f)


def expected_range(gt, x, y, ang, max_range, step=0.01):
    cs, w, h, grid = gt["cell_size"], gt["width_cells"], gt["height_cells"], gt["grid"]
    c, s = math.cos(ang), math.sin(ang)
    r = step
    while r <= max_range:
        ix, iy = int((x + r * c) // cs), int((y + r * s) // cs)
        if ix < 0 or iy < 0 or ix >= w or iy >= h or grid[iy][ix] in BLOCKING:
            return r
        r += step
    return INF


def score_conventions(gt, pose, ranges, fov, max_range, min_range):
    """pose=(x, y, yaw_rad) from ground truth. Returns {convention: mean abs range error (m)}."""
    x, y, yaw = pose
    res = len(ranges)
    out = {}
    for name, f in CONVENTIONS.items():
        tot, n = 0.0, 0
        for i, m in enumerate(ranges):
            e = expected_range(gt, x, y, yaw + f(i, fov, res), max_range)
            if e < min_range:
                continue
            m = max_range if m == INF or m != m else min(m, max_range)
            e = max_range if e == INF else e
            tot += abs(m - e)
            n += 1
        out[name] = tot / n if n else INF
    return out


def compass_yaw(v):
    """ENU: north = +y world. Returns robot yaw in degrees (0 = facing +x, + = left/CCW)."""
    return math.degrees(math.atan2(v[0], v[1]))


def main():
    from controller import Supervisor  # only exists inside Webots (or the test mock)

    robot = Supervisor()
    dt = int(robot.getBasicTimeStep())
    left, right = robot.getDevice("left motor"), robot.getDevice("right motor")
    for m in (left, right):
        m.setPosition(float("inf"))
        m.setVelocity(0.0)
    gps, compass, lidar = robot.getDevice("gps"), robot.getDevice("compass"), robot.getDevice("lidar")
    gps.enable(dt)
    compass.enable(dt)
    lidar.enable(dt)
    node = robot.getSelf()
    gt = load_gt()

    def truth():
        p, o = node.getPosition(), node.getOrientation()
        return p[0], p[1], math.atan2(o[3], o[0])

    def run_steps(n):
        for _ in range(n):
            if robot.step(dt) == -1:
                raise SystemExit

    def drive(vl, vr, until, timeout=10.0):
        t0 = robot.getTime()
        left.setVelocity(vl)
        right.setVelocity(vr)
        while not until() and robot.getTime() - t0 < timeout:
            run_steps(1)
        left.setVelocity(0.0)
        right.setVelocity(0.0)
        run_steps(15)  # settle

    fov, res = lidar.getFov(), lidar.getHorizontalResolution()
    rmin, rmax = lidar.getMinRange(), lidar.getMaxRange()
    print(f"[CHECK] lidar: res={res} fov={fov:.5f} rad range=[{rmin}, {rmax}]  timestep={dt} ms")
    run_steps(5)  # first measurements need one sampling period

    samples = []

    def sample(label):
        x, y, yaw = truth()
        g = gps.getValues()
        c = compass.getValues()
        rng = list(lidar.getRangeImage())
        gps_err = math.hypot(g[0] - x, g[1] - y)
        yaw_err = wrap_deg(compass_yaw(c) - math.degrees(yaw))
        sc = score_conventions(gt, (x, y, yaw), rng, fov, rmax, rmin)
        samples.append((gps_err, yaw_err, sc))
        best = min(sc, key=sc.get)
        finite = sum(1 for r in rng if r != INF)
        print(f"[CHECK] {label}: truth=({x:.3f},{y:.3f},{math.degrees(yaw):+.1f}deg) "
              f"gps_err={gps_err*1000:.1f}mm compass_err={yaw_err:+.2f}deg compass_vec=({c[0]:.3f},{c[1]:.3f},{c[2]:.3f}) "
              f"lidar_hits={finite}/{len(rng)}")
        print("        lidar MAE per convention: " + "  ".join(f"{k.split()[0]}={v:.3f}m" for k, v in sc.items())
              + f"   best={best.split()[0]}")

    sample("A start        ")
    drive(-0.05, 0.05, lambda: math.degrees(truth()[2]) > 85, timeout=8.0)
    sample("B turned left  ")
    x0, y0, _ = truth()
    drive(0.2, 0.2, lambda: math.hypot(truth()[0] - x0, truth()[1] - y0) > 0.4, timeout=6.0)
    sample("C drove ~0.4 m ")

    gps_max = max(s[0] for s in samples)
    yaw_max = max(abs(s[1]) for s in samples)
    mean_sc = {k: sum(s[2][k] for s in samples) / len(samples) for k in CONVENTIONS}
    best = min(mean_sc, key=mean_sc.get)
    ok_gps, ok_cmp = gps_max < 0.02, yaw_max < 2.0
    ok_lid = best == EXPECTED and mean_sc[best] < 0.10
    print("[CHECK] ---- summary ----")
    print(f"[CHECK] GPS     : {'PASS' if ok_gps else 'FAIL'} (max error {gps_max*1000:.1f} mm)")
    print(f"[CHECK] Compass : {'PASS' if ok_cmp else 'FAIL'} (max yaw error {yaw_max:.2f} deg, formula atan2(v[0], v[1]))")
    print(f"[CHECK] Lidar   : {'PASS' if ok_lid else 'FAIL'} (best convention = {best}, mean error {mean_sc[best]:.3f} m; "
          f"expected {EXPECTED})")
    print("[CHECK] mean MAE: " + "  ".join(f"{k.split()[0]}={v:.3f}" for k, v in mean_sc.items()))
    print(f"[CHECK] RESULT: {'ALL SENSORS PASS' if (ok_gps and ok_cmp and ok_lid) else 'NEEDS ADJUSTMENT (send me this log)'}")
    print("[CHECK] finished. You can copy the log now.")
    while robot.step(dt) != -1:
        pass


if __name__ == "__main__":
    main()
