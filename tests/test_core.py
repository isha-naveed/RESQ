import math

import numpy as np
import pytest

from resq.allocator import allocate, robot_costmap
from resq.floorplan import load, parse, to_wbt
from resq.frontier import find_frontiers
from resq.grid import FREE, OCC, UNKNOWN, OccupancyGrid, SharedMap
from resq.offline_sim import RES, raycast, run
from resq.planning import astar, dijkstra_costs, inflate, simplify
from resq.schema import AERO, SERPENT, TERRA, scan, telemetry


# ---------------------------------------------------------------- grid
def test_grid_scan_marks_walls_free_and_unknown():
    g = OccupancyGrid(10, 10, 0.1)
    occ = np.zeros((100, 100), bool)
    occ[0, :] = occ[-1, :] = occ[:, 0] = occ[:, -1] = True   # 10x10 m box
    angles = np.linspace(-math.pi, math.pi, 360, endpoint=False)
    rng = raycast(occ, (5.0, 5.0, 0.0), angles, 8.0)
    g.update_scan((5.0, 5.0, 0.0), angles, rng, 8.0)
    s = g.state()
    assert s[50, 50] == FREE
    assert s[50, 99] == OCC and s[99, 50] == OCC and s[0, 50] == OCC
    g2 = OccupancyGrid(10, 10, 0.1)
    assert (g2.state() == UNKNOWN).all()


def test_grid_no_return_is_free_only():
    g = OccupancyGrid(10, 10, 0.1)
    g.update_scan((5, 5, 0), [0.0], [float("inf")], 3.0)
    s = g.state()
    assert s[50, 60] == FREE and not (s == OCC).any()


def test_shared_map_aerial_free_does_not_override_ground():
    m = SharedMap(10, 10, 0.1)
    m.update("aerial", (5, 5, 0), [0.0], [float("inf")], 3.0)     # drone flew over (5..8, 5)
    assert m.ground_view()[50, 60] == UNKNOWN                      # ground still unknown
    assert m.display_view()[50, 60] == 2                           # shown as aerial-only free
    m.update("aerial", (5, 5, 0), [0.0], [2.0], 6.0)               # wall seen at x=7
    assert m.ground_view()[50, 70] == OCC                          # walls are real for everybody


# ---------------------------------------------------------------- planning
def test_inflate_and_astar_gap():
    b = np.zeros((40, 40), bool)
    b[:, 20] = True
    b[19:24, 20] = False            # 5-cell gap
    assert astar(b, (5, 20), (35, 20)) is not None
    big = inflate(b, 3.2)           # TERRA-like footprint closes a 5-cell gap
    assert astar(big, (5, 20), (35, 20)) is None
    small = inflate(b, 1.2)         # SERPENT-like footprint passes
    p = astar(small, (5, 20), (35, 20))
    assert p is not None and p[0] == (5, 20) and p[-1] == (35, 20)


def test_dijkstra_matches_astar_and_simplify():
    b = np.zeros((30, 30), bool)
    b[10:20, 15] = True
    d = dijkstra_costs(b, (2, 15))
    p = astar(b, (2, 15), (28, 15))
    cost = sum(math.hypot(q[0] - r[0], q[1] - r[1]) for r, q in zip(p, p[1:]))
    assert d[15, 28] == pytest.approx(cost, rel=1e-6)
    sp = simplify(p, b)
    assert len(sp) < len(p) and sp[0] == p[0] and sp[-1] == p[-1]


def test_start_inside_inflation_can_escape():
    view = np.zeros((30, 30), np.int8)
    view[:, 10] = OCC
    start = (11, 15)                 # right next to the wall, inside TERRA's inflation
    blocked, extra = robot_costmap(view, TERRA, 0.1, start)
    assert astar(blocked, start, (25, 15), extra) is not None


# ---------------------------------------------------------------- frontier / allocation
def test_frontiers():
    view = np.full((20, 20), UNKNOWN, np.int8)
    view[5:15, 5:15] = FREE
    f = find_frontiers(view, 1)
    assert len(f) == 1 and f[0].size == 36
    view[:] = FREE
    assert find_frontiers(view, 1) == []


def test_allocation_is_capability_aware_and_spreads_robots():
    view = np.full((60, 120), UNKNOWN, np.int8)
    view[10:50, 5:115] = FREE
    view[10:50, 60] = OCC
    view[28:33, 60] = FREE                      # 5-cell gap in the middle wall
    views = {"ground": view, "aerial": view}
    robots = [("TERRA", TERRA, (20, 30)), ("SERPENT", SERPENT, (21, 31))]
    a = allocate(robots, views, 0.1, min_frontier=3)
    assert set(a) == {"TERRA", "SERPENT"}
    assert a["TERRA"].goal != a["SERPENT"].goal
    # TERRA alone, standing on the right side of the wall: left side reachable only via 5-cell gap -> not for TERRA
    right = allocate([("TERRA", TERRA, (100, 30))], views, 0.1, min_frontier=3)
    for asg in right.values():
        assert asg.goal[0] > 60


def test_schema_roundtrip():
    m = telemetry("TERRA", (1, 2, 0.5), "EXPLORING", goal=(3, 4))
    assert m["type"] == "telemetry" and m["pose"] == [1.0, 2.0, 0.5]
    s = scan("AERO", (0, 0, 0), [0.0, 1.0], [float("inf"), 2.0], 8.0)
    assert s["ranges"][0] is None and s["ranges"][1] == 2.0


# ---------------------------------------------------------------- floor plan
@pytest.fixture(scope="module")
def plan():
    return load("floorplans/resq_v0.txt")


def test_floorplan_rejects_ragged_rows():
    with pytest.raises(ValueError):
        parse("####\n###\n")


def test_floorplan_basics(plan):
    assert (plan.w, plan.h) == (40, 24) and plan.width_m == 20.0 and plan.height_m == 12.0
    assert [v["id"] for v in plan.victims] == [1, 2, 3, 4]
    assert len(plan.spawn_points(3)) == 3
    wbt = to_wbt(plan, "R2025a")
    assert wbt.startswith("#VRML_SIM R2025a utf8") and wbt.count("DEF VICTIM_") == 4


def _reachable(plan, radius_m, goal_xy, spawn=0):
    occ, _, _ = plan.fine(RES)
    blocked = inflate(occ, radius_m / RES)
    sx, sy = plan.spawn_points(3)[spawn]
    d = dijkstra_costs(blocked, (int(sx / RES), int(sy / RES)))
    return bool(np.isfinite(d[int(goal_xy[1] / RES), int(goal_xy[0] / RES)]))


def test_heterogeneity_is_real(plan):
    v = {x["id"]: (x["x"], x["y"]) for x in plan.victims}
    for vid in (1, 2, 4):
        assert _reachable(plan, TERRA.radius_m, v[vid])
    assert not _reachable(plan, TERRA.radius_m, v[3])          # behind the 0.5 m gap
    for vid in (1, 2, 3, 4):
        assert _reachable(plan, SERPENT.radius_m, v[vid])


# ---------------------------------------------------------------- offline sanity sim
def test_exploration_end_to_end(plan):
    solo = run(plan, ["TERRA"], t_max=600)
    team = run(plan, ["TERRA", "SERPENT", "AERO"], t_max=600)
    assert 0.80 < solo["coverage"] < 0.97          # cannot see room C
    assert 3 not in solo["found"]
    assert team["coverage"] > 0.97
    assert set(team["found"]) == {1, 2, 3, 4}
    assert max(v["t"] for v in team["found"].values()) < max(v["t"] for v in solo["found"].values()) + 200
