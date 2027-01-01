"""TERRA movement test v2 (temporary, test-only).

Checks, with safe speeds and a safety stop:
  * both tracks respond, forward and reverse
  * left/right turn direction (via yaw, needs `supervisor TRUE` on TERRA)
  * front/rear IR sensors react near a wall
Prints a short PASS/CHECK summary at the end. Run it ONCE, do not press
Reset until "movement test finished" appears.

World frame (ENU): x east, y north, z up. Yaw 0 = facing +x,
positive yaw = counter-clockwise = turning LEFT.
"""
import math

from controller import Supervisor

# --- test parameters (tuned for the 0.12 m Surveyor; max velocity is 10 m/s!) ---
V_MOVE = 0.20       # m/s  forward / reverse
V_TURN = 0.05       # m/s  per track, opposite signs for turning in place
T_MOVE = 3.0        # s    -> about 0.6 m expected
T_TURN = 1.5        # s    -> about 100 deg expected (slip may reduce it)
SAFE_IR = 100.0     # IR value (higher = closer; 144 ~ 0.1 m). Abort a move above this.

robot = Supervisor()  # needed for getSelf(); works as a normal robot if supervisor FALSE
dt = int(robot.getBasicTimeStep())

left = robot.getDevice("left motor")
right = robot.getDevice("right motor")
for m in (left, right):
    m.setPosition(float("inf"))
    m.setVelocity(0.0)

sensors = {}
for n in ("ds0", "ds1", "ds2", "ds3"):
    s = robot.getDevice(n)
    s.enable(dt)
    sensors[n] = s

node = None
try:
    node = robot.getSelf()
except Exception:
    node = None

print(f"[TERRA] timestep={dt} ms, motor max={min(left.getMaxVelocity(), right.getMaxVelocity()):.1f} m/s")
print(f"[TERRA] V_MOVE={V_MOVE} m/s for {T_MOVE}s, V_TURN={V_TURN} m/s for {T_TURN}s")
if node is None:
    print("[TERRA] WARNING: supervisor FALSE -> no position/yaw. Add `supervisor TRUE` to TERRA.")


def pose():
    """(x, y, yaw_deg) or None."""
    if node is None:
        return None
    p = node.getPosition()
    o = node.getOrientation()  # 3x3 rotation matrix, row-major
    return (p[0], p[1], math.degrees(math.atan2(o[3], o[0])))


def wrap(a):
    return (a + 180.0) % 360.0 - 180.0


def ir():
    return {k: round(s.getValue(), 1) for k, s in sensors.items()}


# (name, left_speed, right_speed, duration_s, guard_sensor or None)
PHASES = [
    ("wait",       0.0,     0.0,     1.0,    None),
    ("forward",    V_MOVE,  V_MOVE,  T_MOVE, "ds0"),
    ("stop",       0.0,     0.0,     1.0,    None),
    ("reverse",   -V_MOVE, -V_MOVE,  T_MOVE, "ds2"),
    ("stop",       0.0,     0.0,     1.0,    None),
    ("turn_left", -V_TURN,  V_TURN,  T_TURN, None),
    ("stop",       0.0,     0.0,     1.0,    None),
    ("turn_right", V_TURN, -V_TURN,  T_TURN, None),
    ("stop",       0.0,     0.0,     1.0,    None),
]

results = {}   # phase name -> (dist_m, dyaw_deg, aborted)
idx = -1
phase_end = 0.0
phase_start_pose = None
aborted = False
finished = False

while robot.step(dt) != -1:
    if finished:
        continue  # keep the simulation alive, robot stopped
    t = robot.getTime()

    # safety stop for the moving phases
    guard = PHASES[idx][4] if 0 <= idx < len(PHASES) else None
    if guard and not aborted and sensors[guard].getValue() > SAFE_IR:
        left.setVelocity(0.0)
        right.setVelocity(0.0)
        aborted = True
        print(f"[TERRA] !! safety stop: {guard}={sensors[guard].getValue():.0f} (wall close)")
        phase_end = t  # end this phase now

    if t >= phase_end:
        # close previous phase
        if idx >= 0:
            name = PHASES[idx][0]
            p1 = pose()
            if p1 is not None and phase_start_pose is not None:
                d = math.hypot(p1[0] - phase_start_pose[0], p1[1] - phase_start_pose[1])
                dy = wrap(p1[2] - phase_start_pose[2])
                if name != "stop" and name != "wait":
                    results[name] = (d, dy, aborted)
                print(f"[TERRA] end {name:<10} x={p1[0]:.3f} y={p1[1]:.3f} yaw={p1[2]:+.1f} deg"
                      f"  (moved {d:.3f} m, turned {dy:+.1f} deg)")
            else:
                print(f"[TERRA] end {name:<10} (no pose)")
        aborted = False
        idx += 1
        if idx >= len(PHASES):
            left.setVelocity(0.0)
            right.setVelocity(0.0)
            finished = True
            # ---- summary ----
            print("[TERRA] ---- summary ----")
            if results:
                f = results.get("forward")
                r = results.get("reverse")
                tl = results.get("turn_left")
                tr = results.get("turn_right")
                if f:
                    print(f"[TERRA] forward : {f[0]:.3f} m  -> {'OK' if f[0] > 0.1 else 'CHECK (barely moved)'}"
                          f"{' (safety stop)' if f[2] else ''}")
                if r:
                    print(f"[TERRA] reverse : {r[0]:.3f} m  -> {'OK' if r[0] > 0.1 else 'CHECK (barely moved)'}"
                          f"{' (safety stop)' if r[2] else ''}")
                if tl:
                    print(f"[TERRA] turn_left  (L=-,R=+): yaw {tl[1]:+.1f} deg -> "
                          f"{'LEFT/CCW as expected' if tl[1] > 5 else 'RIGHT/CW (reversed!)' if tl[1] < -5 else 'CHECK (no turn)'}")
                if tr:
                    print(f"[TERRA] turn_right (L=+,R=-): yaw {tr[1]:+.1f} deg -> "
                          f"{'RIGHT/CW as expected' if tr[1] < -5 else 'LEFT/CCW (reversed!)' if tr[1] > 5 else 'CHECK (no turn)'}")
            print("[TERRA] movement test finished. Do not press Reset until you copied the log.")
            continue
        name, l, r, d, _g = PHASES[idx]
        left.setVelocity(l)
        right.setVelocity(r)
        phase_end = t + d
        phase_start_pose = pose()
        print(f"[TERRA] >>> {name:<10} L={l:+.2f} R={r:+.2f} for {d}s  IR={ir()}")