import json
import math
import os

import numpy as np
import pytest

from controllers.resq_robot import resq_robot as rr
from resq import schema
from server.mission import RES, Mission
from tests.sim_webots import SimRobot


def scan_msg(sim, status="IDLE", cmd_id=0):
    return {"robot": "TERRA", "t": sim.t, "pose": [sim.x, sim.y, sim.yaw], "fov": sim.fov,
            "ranges": [None if v == float("inf") else v for v in sim._scan()], "max_range": 6.0,
            "status": status, "cmd_id": cmd_id}


@pytest.fixture
def mission(tmp_path):
    m = Mission(log_dir=str(tmp_path), run_name="t")
    yield m
    m.close()


# ---------------------------------------------------------------- controller pieces
def test_controller_config_matches_schema():
    c, s = rr.ROBOTS["TERRA"], schema.LIVE_CONFIGS["TERRA"]
    assert c["radius"] == s.radius_m and c["lidar_range"] == s.lidar_range and c["cruise"] == s.max_speed


def test_ray_angle_convention_is_verified_one():
    fov, n = 6.28318, 90
    assert rr.ray_angle(0, n, fov) == pytest.approx(fov / 2 - 0.5 * fov / n)       # index 0 = left
    assert rr.ray_angle(n - 1, n, fov) < 0 < rr.ray_angle(0, n, fov)


def test_navigator_turns_then_drives_then_arrives_and_blocks():
    nav = rr.Navigator(rr.ROBOTS["TERRA"])
    assert nav.update(0, (0, 0, 0), 5) == (0.0, 0.0) and nav.status == "IDLE"
    assert nav.set_command({"cmd_id": 1, "task": "GOTO", "path": [[1.0, 1.0]]})
    assert not nav.set_command({"cmd_id": 1, "task": "WAIT", "path": []})           # stale/duplicate ignored
    l, r = nav.update(0, (0, 0, 0), 5)                                              # target at +45 deg: turn left
    assert r > l and nav.status == "FOLLOWING"
    l, r = nav.update(1, (0, 0, math.pi / 4), 5)                                    # facing it: straight
    assert l == pytest.approx(r) and l > 0.1
    assert nav.update(2, (0.9, 0.95, math.pi / 4), 5) == (0.0, 0.0) and nav.status == "ARRIVED"
    nav.set_command({"cmd_id": 2, "task": "GOTO", "path": [[5.0, 0.0]]})
    assert nav.update(3, (0, 0, 0), 0.05) == (0.0, 0.0) and nav.status == "BLOCKED"  # wall right in front
    nav.set_command({"cmd_id": 3, "task": "GOTO", "path": [[5.0, 0.0]]})
    nav.update(10, (0, 0, 0), 5)
    nav.update(40, (0, 0, 0), 5)                                                    # no progress for 30 s
    assert nav.status == "BLOCKED"


def test_front_clearance_only_sees_the_swept_corridor():
    n, fov = 90, 6.28318
    far = [0.5] * n
    assert rr.front_clearance(far, fov, 0.09) == pytest.approx(0.5, abs=0.02)
    wall_side = list(far)                                       # a wall 0.12 m to the LEFT must not count
    i_left = min(range(n), key=lambda i: abs(rr.ray_angle(i, n, fov) - math.pi / 2))
    wall_side[i_left] = 0.12
    assert rr.front_clearance(wall_side, fov, 0.09) > 0.4
    ahead = list(far)                                           # an obstacle 0.08 m dead ahead must count
    i_fwd = min(range(n), key=lambda i: abs(rr.ray_angle(i, n, fov)))
    ahead[i_fwd] = 0.08
    assert rr.front_clearance(ahead, fov, 0.09) == pytest.approx(0.08, abs=0.01)


# ---------------------------------------------------------------- mission logic
def test_first_update_gives_a_goto_command_with_a_path(mission):
    sim = SimRobot()
    cmd = mission.on_update(scan_msg(sim))
    assert cmd["task"] == "GOTO" and cmd["cmd_id"] == 1 and len(cmd["path"]) >= 1
    assert mission.coverage() > 0.01
    # the plan must not cut through occupied space (check every segment against ground truth)
    pts = [(sim.x, sim.y)] + [tuple(p) for p in cmd["path"]]
    for (ax, ay), (bx, by) in zip(pts, pts[1:]):
        for k in range(21):
            px, py = ax + (bx - ax) * k / 20, ay + (by - ay) * k / 20
            assert not sim.occ[int(py // RES), int(px // RES)]


def test_command_is_idempotent_until_robot_acks_and_arrives(mission):
    sim = SimRobot()
    c1 = mission.on_update(scan_msg(sim))
    c2 = mission.on_update(scan_msg(sim, "FOLLOWING", c1["cmd_id"]))               # still executing -> same command
    assert c2["cmd_id"] == c1["cmd_id"]
    c3 = mission.on_update(scan_msg(sim, "ARRIVED", c1["cmd_id"]))                 # arrived -> a new task
    assert c3["cmd_id"] == c1["cmd_id"] + 1


def test_blocked_goal_is_remembered_and_avoided(mission):
    sim = SimRobot()
    c1 = mission.on_update(scan_msg(sim))
    c2 = mission.on_update(scan_msg(sim, "BLOCKED", c1["cmd_id"]))             # 1st block: just re-plan
    assert c2["cmd_id"] > c1["cmd_id"] and not mission.robots["TERRA"].bad_goals
    r = mission.robots["TERRA"]
    r.goal_cell = tuple(c1["goal"] and (int(c1["goal"][0] / RES), int(c1["goal"][1] / RES)))
    r.block_count[r.goal_cell] = 1
    mission.on_update(scan_msg(sim, "BLOCKED", r.cmd["cmd_id"]))                # repeated block: blacklist
    assert r.bad_goals


def test_stuck_detection_replans(mission):
    sim = SimRobot()
    c1 = mission.on_update(scan_msg(sim))
    sim.t += 25.0                                                                   # 25 s, robot did not move
    c2 = mission.on_update(scan_msg(sim, "FOLLOWING", c1["cmd_id"]))
    assert any("stuck" in e["text"] for e in mission.events)
    assert c2["cmd_id"] > c1["cmd_id"]


def test_logs_written_and_parseable(mission):
    sim = SimRobot()
    mission.on_update(scan_msg(sim))
    mission.close()
    d = mission.run_dir
    tele = [json.loads(l) for l in open(os.path.join(d, "telemetry.jsonl"))]
    evts = [json.loads(l) for l in open(os.path.join(d, "events.jsonl"))]
    assert tele and tele[0]["type"] == "telemetry" and tele[0]["robot"] == "TERRA" and "coverage" in tele[0]
    assert any("connected" in e["text"] for e in evts) and any("frontier" in e["text"] for e in evts)
    assert json.load(open(os.path.join(d, "meta.json")))["res"] == RES


def test_snapshot_shape(mission):
    mission.on_update(scan_msg(SimRobot()))
    s = mission.snapshot()
    assert len(s["map"]) == 120 and len(s["map"][0]) == 200 and set("".join(s["map"])) <= set("u.#a")
    assert s["robots"][0]["name"] == "TERRA" and 0 < s["coverage"] <= 1
