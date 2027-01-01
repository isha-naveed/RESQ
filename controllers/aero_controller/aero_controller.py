"""AERO: SUPERVISOR-CONTROLLED flyer. It is moved kinematically; this is NOT drone flight physics.
Real parts: its downward camera (Webots recognition) and the mission-server link."""
import math
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "resq_robot"))
import resq_robot as rr  # noqa: E402

ALT, SPEED, CLIMB = 3.2, 1.0, 0.8


def main():
    from controller import Supervisor
    robot = Supervisor()
    dt = int(robot.getBasicTimeStep())
    field = robot.getSelf().getField("translation")
    cam = robot.getDevice("rcam")
    cam.enable(dt * 8)
    cam.recognitionEnable(dt * 8)
    nodes = [robot.getFromDef("PROP_%d" % i) for i in range(4)]
    props = [n.getField("rotation") for n in nodes if n is not None]
    link = rr.Link(os.environ.get("RESQ_SERVER", "http://127.0.0.1:8000"))
    path, cmd_id, status, next_send = [], 0, "IDLE", 0.0
    while robot.step(dt) != -1:
        t, h = robot.getTime(), dt / 1000.0
        x, y, z = field.getSFVec3f()
        for i, prop in enumerate(props):                 # spinning blades (visual)
            prop.setSFRotation([0, 0, 1, (t * 23.0 * (1 if i % 2 else -1)) % 6.283])
        cmd = link.poll()
        if cmd and int(cmd.get("cmd_id", 0)) > cmd_id:
            cmd_id = int(cmd["cmd_id"])
            path = [tuple(p) for p in cmd.get("path") or []]
            status = "FOLLOWING" if path else "IDLE"
        if path:
            z = min(ALT, z + CLIMB * h)
            if z >= ALT:
                tx, ty = path[0]
                d = math.hypot(tx - x, ty - y)
                if d <= SPEED * h:
                    x, y = tx, ty
                    path.pop(0)
                    if not path:
                        status = "ARRIVED"
                else:
                    x, y = x + (tx - x) / d * SPEED * h, y + (ty - y) / d * SPEED * h
            field.setSFVec3f([x, y, z])
        if t >= next_send:
            next_send = t + 0.5
            # downward camera: image forward = world down, so map camera axes into the robot frame
            seen = []
            for obj in cam.getRecognitionObjects():
                if obj.getModel() == "victim":
                    p = obj.getPosition()
                    seen.append([round(x + p[2], 3), round(y + p[1], 3)])
            link.send({"robot": "AERO", "t": round(t, 3), "pose": [round(x, 4), round(y, 4), 0.0],
                       "status": status, "cmd_id": cmd_id, "detections": seen if z > 1.5 else [],
                       "gated": "gated" in sys.argv[1:]})


if __name__ == "__main__":
    main()
