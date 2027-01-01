"""End-to-end (offline): production controller -> HTTP -> mission server -> planner -> controller.
Only Webots itself is replaced (tests/sim_webots.py). Slow test (~1 min)."""
import json
import os
import socket
import threading
import time

import pytest
import uvicorn

from controllers.resq_robot import resq_robot as rr
from server.app import create_app
from server.mission import Mission
from tests.sim_webots import SimRobot


def _free_port():
    s = socket.socket()
    s.bind(("127.0.0.1", 0))
    p = s.getsockname()[1]
    s.close()
    return p


@pytest.fixture
def live_server(tmp_path):
    app = create_app(lambda: Mission(log_dir=str(tmp_path), run_name="itest"))
    port = _free_port()
    srv = uvicorn.Server(uvicorn.Config(app, host="127.0.0.1", port=port, log_level="error"))
    th = threading.Thread(target=srv.run, daemon=True)
    th.start()
    for _ in range(100):
        if srv.started:
            break
        time.sleep(0.05)
    yield app, f"http://127.0.0.1:{port}", tmp_path
    srv.should_exit = True
    th.join(timeout=5)
    app.state.mission.close()


def test_terra_explores_the_building_end_to_end(live_server):
    app, url, tmp = live_server
    app.state.mission.expected = 0      # exploration-only run: no camera, so no registered victims
    sim = SimRobot()
    t0 = time.time()
    rr.run(sim, url, threaded=False, max_time=1500, log=lambda *_: None)
    m = app.state.mission
    done = [e["t"] for e in m.events if e.get("mission_complete")]
    print(f"\n[integration] explored in sim_t={done[0] if done else None}s; sim_t_end={sim.t:.0f}s wall={time.time() - t0:.0f}s coverage={m.coverage():.3f} "
          f"dist={sim.path_len:.1f}m collisions={sim.collisions} complete={m.complete}")
    assert m.coverage() > 0.93                        # TERRA's footprint passes every gap: whole building
    assert sim.collisions == 0                        # lidar guard + inflated planning kept it off the walls
    assert m.complete                                 # it also knew when to stop
    evts = [json.loads(l) for l in open(os.path.join(m.run_dir, "events.jsonl"))]
    tele = [json.loads(l) for l in open(os.path.join(m.run_dir, "telemetry.jsonl"))]
    assert len(tele) > 50 and tele[-1]["coverage"] > 0.93
    assert any(e.get("mission_complete") for e in evts)
    assert app.state.mission.snapshot()["coverage"] == pytest.approx(m.coverage(), abs=1e-3)


def test_robot_waits_politely_when_server_is_down():
    sim = SimRobot()
    msgs = []
    rr.run(sim, "http://127.0.0.1:9", threaded=False, max_time=3.0, log=msgs.append)
    assert sim.path_len == 0 and sim.collisions == 0
    assert any("not reachable" in str(x) for x in msgs)


def test_http_api_and_websocket(live_server):
    import requests
    from websockets.sync.client import connect
    app, url, _ = live_server
    assert requests.get(url + "/health").json()["ok"]
    assert requests.get(url + "/").status_code == 200 and "RESQ" in requests.get(url + "/").text
    with connect(url.replace("http", "ws") + "/ws/dashboard") as ws:
        snap = json.loads(ws.recv())
        assert "map" in snap and "robots" in snap


def test_threaded_link_delivers_commands(live_server):
    app, url, _ = live_server
    sim = SimRobot()
    link = rr.Link(url, threaded=True, log=lambda *_: None)
    from tests.test_mission import scan_msg
    link.send(scan_msg(sim))
    cmd = None
    for _ in range(100):
        cmd = link.poll()
        if cmd:
            break
        time.sleep(0.05)
    assert cmd and cmd["task"] == "GOTO" and link.ok


def test_threaded_mode_as_used_in_webots_explores_without_collisions(live_server):
    """Same as the real controller: HTTP in a background thread (commands arrive late)."""
    app, url, _ = live_server
    sim = SimRobot()
    real_step = sim.step

    def slow_step(dt):               # ~real-time pacing so the thread keeps up (80x faster than Webots RT)
        time.sleep(0.0004)
        return real_step(dt)
    sim.step = slow_step
    rr.run(sim, url, threaded=True, max_time=240, log=lambda *_: None)
    m = app.state.mission
    print(f"\n[threaded] coverage={m.coverage():.3f} collisions={sim.collisions} dist={sim.path_len:.1f}")
    assert sim.collisions == 0 and m.coverage() > 0.6
