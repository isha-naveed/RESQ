import math
import sys

import pytest

from controllers.terra_sensor_check import terra_sensor_check as tsc
from resq.floorplan import load, to_wbt, terra_node
from tests.mock_webots import make_module

GT = tsc.load_gt("worlds/resq_v0_gt.json")


# ---------------------------------------------------------------- world generation
def test_world_with_terra_has_sensors_and_valid_structure():
    plan = load("floorplans/resq_v0.txt")
    w = to_wbt(plan, "R2025a", terra=True)
    assert w.startswith("#VRML_SIM R2025a utf8")
    assert w.index("EXTERNPROTO") < w.index("WorldInfo")            # EXTERNPROTO before any node
    assert 'DEF TERRA SurveyorSrv1' in w and 'controller "terra_sensor_check"' in w
    for dev in ('GPS {', 'Compass {', 'Lidar {', 'name "gps"', 'name "compass"', 'name "lidar"'):
        assert dev in w
    assert "numberOfLayers 1" in w and "supervisor TRUE" in w
    assert w.count("DEF VICTIM_") == 4
    assert w.count("{") == w.count("}")
    fov = float(w.split("fieldOfView ")[1].split()[0])
    assert 0 < fov <= 2 * math.pi                                    # Webots field limit
    # without terra the old world is unchanged (no robot, no EXTERNPROTO)
    plain = to_wbt(plan, "R2025a")
    assert "SurveyorSrv1" not in plain and "EXTERNPROTO" not in plain


def test_terra_spawns_in_free_base_cell_facing_clear_space():
    plan = load("floorplans/resq_v0.txt")
    x, y = plan.spawn_points(1)[0]
    assert GT["grid"][int(y // 0.5)][int(x // 0.5)] == 4             # base cell
    # 1 m of free space in front (+x) and to the left (+y), needed by the sensor check manoeuvre
    assert tsc.expected_range(GT, x, y, 0.0, 6.0) > 1.0
    assert tsc.expected_range(GT, x, y, math.pi / 2, 6.0) > 1.0


# ---------------------------------------------------------------- checker logic
def test_expected_range_matches_known_walls():
    # x=1.25,y=1.25 facing west: inner face of the west wall is at x=0.5 -> 0.75 m
    assert tsc.expected_range(GT, 1.25, 1.25, math.pi, 6.0) == pytest.approx(0.75, abs=0.02)
    assert tsc.expected_range(GT, 1.25, 1.25, -math.pi / 2, 6.0) == pytest.approx(0.75, abs=0.02)


def test_compass_formula_all_headings():
    for deg in (-170, -90, -30, 0, 45, 90, 135, 179):
        yaw = math.radians(deg)
        v = (math.sin(yaw), math.cos(yaw), 0)                        # north (0,1) seen in the robot frame
        assert tsc.compass_yaw(v) == pytest.approx(deg, abs=1e-6)


@pytest.mark.parametrize("conv", list(tsc.CONVENTIONS))
def test_checker_identifies_each_ray_convention(conv):
    rng = [tsc.expected_range(GT, 2.0, 1.5, 0.3 + tsc.CONVENTIONS[conv](i, 6.28318, 90), 6.0) for i in range(90)]
    sc = tsc.score_conventions(GT, (2.0, 1.5, 0.3), rng, 6.28318, 6.0, 0.05)
    assert min(sc, key=sc.get) == conv and sc[conv] < 0.02


def _run(monkeypatch, capsys, **kw):
    mod = make_module(GT, kw.pop("convention", tsc.EXPECTED), **kw)
    monkeypatch.setitem(sys.modules, "controller", mod)
    tsc.main()
    return capsys.readouterr().out


def test_sensor_check_passes_with_correct_sensors(monkeypatch, capsys):
    out = _run(monkeypatch, capsys)
    assert "GPS     : PASS" in out and "Compass : PASS" in out and "Lidar   : PASS" in out
    assert "ALL SENSORS PASS" in out and "B turned left" in out


def test_sensor_check_flags_wrong_lidar_convention(monkeypatch, capsys):
    out = _run(monkeypatch, capsys, convention="c4 centre, index0=right")
    assert "Lidar   : FAIL" in out and "best convention = c4" in out and "NEEDS ADJUSTMENT" in out


def test_sensor_check_flags_gps_offset_and_compass_swap(monkeypatch, capsys):
    out = _run(monkeypatch, capsys, gps_bias=0.2)
    assert "GPS     : FAIL" in out
    out = _run(monkeypatch, capsys, compass_swap=True)
    assert "Compass : FAIL" in out
