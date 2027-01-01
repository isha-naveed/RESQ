"""Offline tests of the mission rules (not evidence about Webots)."""
import pytest

from resq.floorplan import load
from server.mission import RES, Mission


@pytest.fixture
def m(tmp_path):
    x = Mission("floorplans/resq_demo.txt", log_dir=str(tmp_path), run_name="d")
    yield x
    x.close()


def msg(name, pose, t, det=(), status="IDLE", cmd_id=0, gated=False, yaw=0.0):
    return {"robot": name, "t": t, "pose": [*pose, yaw], "status": status, "cmd_id": cmd_id,
            "detections": list(det), "gated": gated, "ranges": [None] * 90, "fov": 6.28318, "max_range": 4.0}


def rescue(m, name, victim_xy, t):
    """Drive the real state machine: detect, assign, en route, reach + confirm, assist."""
    x, y = victim_xy
    cmd = m.on_update(msg(name, (x - 1.0, y), t))
    m.on_update(msg(name, (x - 0.9, y), t + 1, status="FOLLOWING", cmd_id=cmd["cmd_id"]))
    for k in range(8):
        cmd = m.on_update(msg(name, (x - 0.6, y), t + 2 + k, det=[victim_xy], cmd_id=cmd["cmd_id"]))
    return m


def test_gated_robot_waits_until_start(m):
    assert m.on_update(msg("TERRA", (1.25, 1.75), 1, gated=True))["task"] == "WAIT"
    assert m.coverage() == 0 and m.status == "STANDBY"
    m.start()
    assert m.on_update(msg("TERRA", (1.25, 1.75), 2, gated=True))["task"] == "GOTO"


def test_three_of_four_is_not_complete_and_fourth_stays_pending(m):
    spots = [(3.0, 2.0), (3.0, 4.0), (5.0, 2.0), (5.0, 4.0)]
    m.on_update(msg("AERO", (3, 3), 1, det=spots))
    for v in m.victims[:3]:
        v["state"] = "RESCUED"
    m._check_complete()
    assert not m.complete and m.pending() == 1
    m._check_stall(500.0)
    assert m.status == "INCOMPLETE" and not m.complete
    assert m.snapshot()["victims"][3]["state"] == "DETECTED"
    assert "1 victim(s) pending" in m.events[-1]["text"]


def test_three_detected_of_four_registered_is_not_complete(m):
    m.on_update(msg("AERO", (3, 3), 1, det=[(3.0, 2.0), (3.0, 4.0), (5.0, 2.0)]))
    for v in m.victims:
        v["state"] = "RESCUED"
    m._check_complete()
    assert not m.complete and m.pending() == 1


def test_completes_only_when_all_are_rescued(m):
    m.expected = 1
    m.on_update(msg("AERO", (3, 3), 1, det=[(3.0, 2.0)]))
    rescue(m, "TERRA", (3.0, 2.0), 2)
    v = m.victims[0]
    assert (v["state"], v["confirmed_by"], v["rescued_by"]) == ("RESCUED", "TERRA", "TERRA")
    assert v["t_detected"] < v["t_confirmed"] < v["t_rescued"]
    assert m.complete and m.status == "COMPLETE"
    frozen = m.snapshot()["elapsed"]                    # the mission clock stops at completion
    m.on_update(msg("TERRA", (3, 2), 500))
    assert m.complete and m.snapshot()["elapsed"] == frozen


def test_assignment_alone_never_rescues(m):
    m.on_update(msg("AERO", (3, 3), 1, det=[(3.0, 2.0)]))
    cmd = m.on_update(msg("TERRA", (2.0, 2.0), 2))
    assert m.victims[0]["state"] == "ASSIGNED"
    for t in range(3, 60, 3):                      # time passes, the camera never sees the victim
        cmd = m.on_update(msg("TERRA", (2.0, 2.0), t, status="FOLLOWING", cmd_id=cmd["cmd_id"]))
    assert m.victims[0]["state"] in ("DETECTED", "ASSIGNED", "EN_ROUTE")
    assert not m.complete and m.victims[0]["confirmed_by"] is None


@pytest.mark.parametrize("name", ["TERRA", "SERPENT", "AERO"])
def test_detection_is_attributed_to_the_robot_that_saw_it(m, name):
    m.on_update(msg(name, (2.0, 2.0), 1, det=[(3.0, 2.0)]))
    assert m.victims[0]["detected_by"] == name and m.victims[0]["seen_by"] == [name]


def test_duplicates_merge_and_keep_first_detector(m):
    m.on_update(msg("TERRA", (2.0, 2.0), 1, det=[(3.0, 2.0)]))
    m.on_update(msg("AERO", (3, 3), 2, det=[(3.2, 2.1)]))
    assert len(m.victims) == 1
    assert m.victims[0]["detected_by"] == "TERRA" and m.victims[0]["seen_by"] == ["TERRA", "AERO"]


def test_fault_releases_victim_to_the_other_robot(m):
    m.on_update(msg("AERO", (3, 3), 1, det=[(3.0, 2.0)]))
    m.on_update(msg("TERRA", (2.0, 2.0), 2))
    assert m.fail("TERRA") and m.victims[0]["state"] == "DETECTED"
    m.on_update(msg("SERPENT", (2.0, 2.5), 3))
    assert m.victims[0]["assigned_to"] == "SERPENT"
    assert m.on_update(msg("TERRA", (2.0, 2.0), 4))["task"] == "WAIT"


def test_dashboard_snapshot_matches_backend(m):
    m.on_update(msg("AERO", (3, 3), 1, det=[(3.0, 2.0)]))
    s = m.snapshot()
    assert (s["status"], s["complete"], s["expected"], s["pending"]) == ("ACTIVE", False, m.expected, m.expected)
    assert s["victims"][0]["detected_by"] == "AERO"


def test_low_opening_is_closed_for_terra_only(m):
    plan = load("floorplans/resq_demo.txt")
    assert plan.crawl_fine(RES).any()
    m.on_update(msg("TERRA", (2.0, 2.0), 1))
    m.on_update(msg("SERPENT", (2.0, 2.5), 1))
    assert m._view_for(m.robots["TERRA"])[m.crawl].min() == 1
    assert m._view_for(m.robots["SERPENT"])[m.crawl].min() != 1


def test_city_world_keeps_robot_devices_and_names():
    from resq.build_city import build
    w = build()
    for token in ("DEF TERRA SurveyorSrv1", "DEF SERPENT Robot", "DEF AERO Robot", 'name "rcam"', 'name "lidar"',
                  'name "gps"', 'name "compass"', 'name "left motor"', 'name "right motor"', 'name "speaker"'):
        assert token in w, token
    assert w.count('model "victim"') == 4


def test_quake_world_keeps_devices_and_hides_nothing_from_the_director():
    import re
    from resq.build_quake import build
    w = build()
    for token in ("DEF TERRA SurveyorSrv1", "DEF SERPENT Robot", "DEF AERO Robot", 'controller "quake_director"',
                  "DEF DUST Fog", "DEF AFTERSHOCK"):
        assert token in w, token
    assert w.count('model "victim"') == 4
    for prefix in ("SKIN", "TRAP", "HIDE", "ROOF", "UP", "RUB", "LITTER"):     # director counts from 0
        assert re.search(r"DEF %s_0 " % prefix, w), prefix
    assert w.count("\nFog {") == 0
