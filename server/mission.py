"""Mission logic (no web framework, fully unit-testable).

Robots POST their state + lidar scan; the mission fuses scans into the shared map, assigns the
best frontier (resq.allocator), plans a path (A* on the robot's own cost map) and answers with a
command. Everything is event-driven on the robots' SIMULATION time, so it behaves the same in
real-time and in Webots fast mode.

Logs (JSON lines, one run folder per server start):
  logs/<run>/telemetry.jsonl  - pose/state/goal/coverage, ~1 line per robot per sim-second
  logs/<run>/events.jsonl     - task assigned / reached / blocked / stuck / exploration complete
  logs/<run>/meta.json        - world, map size, resolution, start time
"""
from __future__ import annotations

import json
import math
import os
import threading
import time
from dataclasses import dataclass, field
from typing import Any, Dict, List, Optional, Tuple

import numpy as np

from resq import schema
from resq.allocator import allocate, robot_costmap
from resq.floorplan import load as load_plan
from resq.frontier import frontier_mask
from resq.grid import AERIAL_FREE, FREE, OCC, UNKNOWN, SharedMap
from resq.planning import astar, dijkstra_costs, inflate, line_of_sight, path_blocked, simplify

RES = 0.1
INF = float("inf")
STUCK_SECONDS = 20.0          # sim seconds without moving 0.10 m while following a path
BAD_GOAL_SECONDS = 40.0       # goals that failed are avoided for this long
CLEARANCE_M = 0.25            # soft cost band around walls for path planning
SMOOTH_MARGIN_M = 0.06        # extra margin when cutting corners (path simplification)
DEAD_AFTER_BLOCKS = 4         # a goal that blocked the robot this many times is given up
RECHECK_DONE_SECONDS = 5.0    # a robot with no reachable frontier re-checks this often
VALIDATE_EVERY = 0.4          # re-validate the active path/goal this often (sim seconds)
CHARS = {UNKNOWN: "u", FREE: ".", OCC: "#", AERIAL_FREE: "a"}


@dataclass
class RobotRec:
    name: str
    cfg: schema.RobotConfig
    pose: Tuple[float, float, float] = (0.0, 0.0, 0.0)
    t: float = 0.0
    status: str = "IDLE"            # reported by the robot: IDLE FOLLOWING ARRIVED BLOCKED
    ack: int = 0                    # last command id the robot says it adopted
    state: str = "IDLE"             # schema.STATES
    cmd: Optional[Dict[str, Any]] = None
    cmd_counter: int = 0
    goal_cell: Optional[Tuple[int, int]] = None
    path: List[List[float]] = field(default_factory=list)
    bad_goals: List[Tuple[Tuple[int, int], float]] = field(default_factory=list)
    anchor: Optional[Tuple[float, float]] = None
    anchor_t: float = 0.0
    last_pose: Optional[Tuple[float, float]] = None
    dist: float = 0.0
    last_validate: float = -1e9
    last_done_check: float = -1e9
    last_log_t: float = -1e9
    n_tasks: int = 0
    block_count: Dict[Tuple[int, int], int] = field(default_factory=dict)
    dead_goals: List[Tuple[int, int]] = field(default_factory=list)
    victim: Optional[int] = None          # id of the victim this robot has to confirm
    face_t: float = -1.0
    victim_limit: float = INF
    cooldown: Dict[int, float] = field(default_factory=dict)
    assist: float = 0.0
    assist_t: float = -1.0
    search_goal: Optional[Tuple[int, int]] = None
    failed: bool = False
    sweep_done: bool = False


MERGE_M = 0.8            # detections closer than this are the same victim
CONFIRM_M = 1.3          # a ground robot must see the victim from this close
STALL_CELLS = 60         # map growth of fewer cells than this does not count as progress
ASSIST_S = 5.0           # sim-seconds the robot must stay on station, seeing the victim, to count as RESCUED
NO_PROGRESS_S = 90.0     # nothing changed for this long: report INCOMPLETE (robots keep searching)
COOLDOWN_S = 25.0        # a robot that gave up on a victim may try again after this
VIEW_RANGE, VIEW_HALF_ANGLE = 2.2, 0.9      # area a ground camera has inspected
BUSY = ("ASSIGNED", "EN_ROUTE", "REACHED", "CONFIRMED")
AERIAL_SWEEP = [(x, y) for i, y in enumerate((2.5, 6.0, 9.5))
                for x in ((2.5, 17.5) if i % 2 == 0 else (17.5, 2.5))]


class Mission:
    def __init__(self, plan_path: str = "floorplans/resq_v0.txt", log_dir: Optional[str] = None,
                 run_name: Optional[str] = None):
        self.plan_path = plan_path
        plan = load_plan(plan_path)
        _g, _w, self.gt_free = plan.fine(RES)
        self.hazard = plan.danger_fine(RES)
        self.crawl = plan.crawl_fine(RES)          # low openings: only SERPENT fits (surveyed, not sensed)
        # Occupancy register: HOW MANY people are reported inside (never where they are).
        self.expected = len(plan.victims)
        self.victims: List[Dict[str, Any]] = []
        self.status = "STANDBY"
        self._progress_t = 0.0
        self.started = False
        self.start_t: Optional[float] = None
        self._grow = (0.0, 0)          # (sim time, known cells) of the last significant map growth
        h, w = self.gt_free.shape
        self.width_m, self.height_m = w * RES, h * RES
        self.smap = SharedMap(self.width_m, self.height_m, RES)
        self.inspected = np.zeros((h, w), dtype=bool)     # cells a ground camera has looked at
        self.robots: Dict[str, RobotRec] = {}
        self.events: List[Dict[str, Any]] = []
        self.lock = threading.RLock()
        self.complete = False
        self.t_complete = None
        self.t_wall0 = time.time()
        self.log_dir = log_dir if log_dir is not None else os.environ.get("RESQ_LOG_DIR", "logs")
        self.run_dir = os.path.join(self.log_dir, run_name or time.strftime("%Y%m%d_%H%M%S"))
        os.makedirs(self.run_dir, exist_ok=True)
        self._tele = open(os.path.join(self.run_dir, "telemetry.jsonl"), "a", encoding="utf-8")
        self._evt = open(os.path.join(self.run_dir, "events.jsonl"), "a", encoding="utf-8")
        with open(os.path.join(self.run_dir, "meta.json"), "w", encoding="utf-8") as f:
            json.dump({"plan": plan_path, "res": RES, "width_m": self.width_m, "height_m": self.height_m,
                       "started": time.strftime("%Y-%m-%d %H:%M:%S"),
                       "configs": {k: schema.config_dict(v) for k, v in schema.LIVE_CONFIGS.items()}}, f)

    # ------------------------------------------------------------------ helpers
    def close(self):
        for f in (self._tele, self._evt):
            try:
                f.close()
            except Exception:
                pass

    def coverage(self) -> float:
        return float((self.smap.known_mask() & self.gt_free).sum() / max(1, self.gt_free.sum()))

    def _cell(self, x: float, y: float) -> Tuple[int, int]:
        return int(math.floor(x / RES)), int(math.floor(y / RES))

    def _view(self, kind: str) -> np.ndarray:
        return self.smap.aerial_view() if kind == "aerial" else self.smap.ground_view()

    def _view_for(self, r: RobotRec) -> np.ndarray:
        v = self._view(r.cfg.kind).copy()
        k = int(round(0.4 / RES))
        v[:k, :] = v[-k:, :] = OCC
        v[:, :k] = v[:, -k:] = OCC
        if r.name == "TERRA" and self.crawl.any():
            v[self.crawl] = OCC
        elif r.name == "SERPENT" and self.crawl.any():
            # surveyed opening (0.3 m): one noisy lidar cell must not close it for SERPENT
            row = (np.arange(v.shape[0]) % 5)[:, None]
            v[self.crawl & (row >= 1) & (row <= 3)] = FREE
        return v

    def _emit(self, level: str, text: str, r: Optional[RobotRec] = None, **extra):
        t = r.t if r else max((x.t for x in self.robots.values()), default=0.0)
        e = schema.event(level, text, r.name if r else None, t=t)
        e.update(extra)
        e["coverage"] = round(self.coverage(), 4)
        e["wall"] = round(time.time() - self.t_wall0, 2)
        self.events.append(e)
        del self.events[:-300]
        self._evt.write(json.dumps(e) + "\n")
        self._evt.flush()

    # ------------------------------------------------------------------ main entry
    def on_update(self, msg: Dict[str, Any]) -> Dict[str, Any]:
        with self.lock:
            name = msg["robot"]
            if name not in self.robots:
                self.robots[name] = RobotRec(name, schema.live_config(name))
                self._emit("info", f"{name} connected", self.robots[name])
            r = self.robots[name]
            x, y, yaw = (float(v) for v in msg["pose"])
            if r.last_pose is not None:
                r.dist += math.hypot(x - r.last_pose[0], y - r.last_pose[1])
            r.last_pose = (x, y)
            r.pose, r.t = (x, y, yaw), float(msg["t"])
            r.status, r.ack = msg.get("status", "IDLE"), int(msg.get("cmd_id", 0))
            if msg.get("gated") and not self.started:      # waiting for the disaster sequence to end
                return {"cmd_id": 0, "task": "WAIT", "goal": None, "path": []}
            if self.start_t is None:
                self.start_t = r.t
            if r.failed:
                return self._response(r)
            self._integrate_scan(r, msg)
            if r.cfg.kind == "ground":
                self._mark_inspected(r.pose)
                self._progress_victim(r)
            self._register_victims(r, msg.get("detections") or [])
            self._check_complete()
            self._check_stall(r.t)
            if self.complete:
                if r.cfg.kind == "ground" and (r.cmd is None or r.cmd["task"] != "WAIT"):
                    r.cmd_counter += 1
                    r.cmd = {"cmd_id": r.cmd_counter, "task": "WAIT", "goal": None, "path": []}
                    r.path, r.goal_cell, r.state = [], None, "IDLE"
                self._log_telemetry(r)
                return self._response(r)
            if r.cfg.kind == "aerial":
                self._aerial_task(r)
            else:
                self._track_progress(r)
                if not self._victim_task(r):
                    self._maybe_new_task(r)
            self._log_telemetry(r)
            return self._response(r)

    def _integrate_scan(self, r: RobotRec, msg: Dict[str, Any]) -> None:
        ranges = msg.get("ranges")
        if not ranges:
            return
        n = len(ranges)
        fov = float(msg.get("fov", 2 * math.pi))
        angles = fov / 2 - (np.arange(n) + 0.5) * fov / n        # index 0 = left (verified in Webots)
        rng = np.array([INF if v is None else float(v) for v in ranges])
        self.smap.update(r.cfg.kind, r.pose, angles, rng, float(msg.get("max_range", r.cfg.lidar_range)))

    # ------------------------------------------------------------------ victims
    def _victim(self, vid: Optional[int]) -> Optional[Dict[str, Any]]:
        return next((v for v in self.victims if v["id"] == vid), None)

    def _register_victims(self, r: RobotRec, detections) -> None:
        seen_now = set()
        for x, y in detections:
            v = min(self.victims, key=lambda v: math.hypot(v["x"] - x, v["y"] - y), default=None)
            d = math.hypot(v["x"] - x, v["y"] - y) if v else INF
            if d > MERGE_M:
                v = {"id": len(self.victims) + 1, "x": round(x, 2), "y": round(y, 2), "state": "DETECTED",
                     "detected_by": r.name, "seen_by": [r.name], "assigned_to": None, "confirmed_by": None,
                     "rescued_by": None, "t_detected": r.t, "t_confirmed": None, "t_rescued": None, "tries": 0}
                self.victims.append(v)
                self._progress_t = r.t
                self._emit("alert", f"Victim V{v['id']} detected by {r.name} at ({x:.1f}, {y:.1f})", r)
                seen_now.add(v["id"])
                continue
            seen_now.add(v["id"])
            if r.name not in v["seen_by"]:
                v["seen_by"].append(r.name)
                self._emit("info", f"{r.name} also sees V{v['id']} (first detected by {v['detected_by']})", r)
            if r.cfg.kind == "ground":                      # closer view: refine the position
                v["x"], v["y"] = round((v["x"] + x) / 2, 2), round((v["y"] + y) / 2, 2)
        v = self._victim(r.victim)
        if v is not None and v["id"] in seen_now:
            self._confirm_or_assist(r, v)

    def _progress_victim(self, r: RobotRec) -> None:
        """ASSIGNED -> EN_ROUTE once the robot has adopted the command."""
        v = self._victim(r.victim)
        if v and v["state"] == "ASSIGNED" and r.cmd and r.ack == r.cmd["cmd_id"]:
            v["state"], self._progress_t = "EN_ROUTE", r.t
            self._emit("info", f"{r.name} en route to V{v['id']}", r)

    def _confirm_or_assist(self, r: RobotRec, v: Dict[str, Any]) -> None:
        """Called only when THIS robot's own camera sees its assigned victim."""
        if math.hypot(r.pose[0] - v["x"], r.pose[1] - v["y"]) > CONFIRM_M:
            return
        if v["state"] in ("ASSIGNED", "EN_ROUTE"):
            v["state"], self._progress_t = "REACHED", r.t
            self._emit("ok", f"{r.name} reached V{v['id']}", r)
            r.cmd_counter += 1                              # stop and face the person
            r.cmd = {"cmd_id": r.cmd_counter, "task": "FACE", "goal": [v["x"], v["y"]], "path": []}
            r.face_t, r.path, r.goal_cell, r.state = r.t, [], None, "CONFIRMING"
        if v["state"] == "REACHED":
            v["state"], v["confirmed_by"], v["t_confirmed"] = "CONFIRMED", r.name, r.t
            r.assist, r.assist_t, r.state = 0.0, r.t, "ASSISTING"
            self._emit("ok", f"Victim V{v['id']} CONFIRMED by {r.name} (own camera)", r)
        elif v["state"] == "CONFIRMED":
            r.assist += min(1.0, max(0.0, r.t - r.assist_t))
            r.assist_t = r.face_t = r.t
            if r.assist >= ASSIST_S:
                v["state"], v["rescued_by"], v["t_rescued"] = "RESCUED", r.name, r.t
                self._progress_t = r.t
                self._emit("ok", f"Victim V{v['id']} RESCUED: {r.name} stayed on station and delivered the rescue beacon", r)
                r.victim, r.cmd, r.goal_cell, r.path, r.state = None, None, None, [], "IDLE"

    def _release(self, r: RobotRec, why: str) -> None:
        v = self._victim(r.victim)
        r.victim, r.cmd, r.goal_cell, r.path, r.state, r.face_t = None, None, None, [], "IDLE", -1.0
        if v and v["state"] in BUSY:
            v["state"], v["assigned_to"], v["confirmed_by"] = "DETECTED", None, None
            v["tries"] = 0
            r.cooldown[v["id"]] = r.t + COOLDOWN_S
            self._emit("warn", f"{r.name} released V{v['id']}: {why}", r)

    def _mark_inspected(self, pose) -> None:
        x, y, yaw = pose
        walls = self.smap.ground_view() == OCC
        a = self._cell(x, y)
        k = int(VIEW_RANGE / RES)
        h, w = self.inspected.shape
        for cy in range(max(0, a[1] - k), min(h, a[1] + k + 1), 2):
            for cx in range(max(0, a[0] - k), min(w, a[0] + k + 1), 2):
                if self.inspected[cy, cx]:
                    continue
                dx, dy = (cx + 0.5) * RES - x, (cy + 0.5) * RES - y
                if math.hypot(dx, dy) > VIEW_RANGE or abs(math.atan2(math.sin(math.atan2(dy, dx) - yaw),
                                                                   math.cos(math.atan2(dy, dx) - yaw))) > VIEW_HALF_ANGLE:
                    continue
                if line_of_sight(walls, a, (cx, cy)):
                    self.inspected[cy:cy + 2, cx:cx + 2] = True

    def _search_task(self, r: RobotRec) -> bool:
        """Frontiers are used up but people are still missing: drive to places no camera has seen."""
        view = self._view_for(r)
        cell = self._cell(r.pose[0], r.pose[1])
        blk, extra = robot_costmap(view, r.cfg, RES, cell, self.hazard, clearance_m=CLEARANCE_M)
        dist = dijkstra_costs(blk, cell, extra)
        for _round in range(2):
            open_ = (view == FREE) & ~self.inspected & np.isfinite(dist) & (dist * RES > 0.6)
            ys, xs = np.nonzero(open_)
            for o in self.robots.values():                    # spread out
                if o is not r and o.search_goal is not None and len(xs):
                    far = np.hypot(xs - o.search_goal[0], ys - o.search_goal[1]) * RES > 2.5
                    if far.any():
                        ys, xs = ys[far], xs[far]
            if len(xs) >= 6:
                break
            self.inspected[:] = False                         # second pass over everything
        if not len(xs):
            return False
        i = int(np.argmin(dist[ys, xs]))
        goal = (int(xs[i]), int(ys[i]))
        cells = astar(blk, cell, goal, extra)
        self.inspected[max(goal[1] - 4, 0):goal[1] + 5, max(goal[0] - 4, 0):goal[0] + 5] = True
        if not cells:
            return False
        cells = simplify(cells, inflate(view == OCC, (r.cfg.radius_m + SMOOTH_MARGIN_M) / RES))
        path = [[(cx + 0.5) * RES, (cy + 0.5) * RES] for cx, cy in (cells[1:] or cells)]
        r.search_goal = goal
        self._goto(r, (0.0, path, goal), "SEARCHING")
        self._emit("info", f"{r.name} searching an area not yet seen by camera ({path[-1][0]:.1f}, {path[-1][1]:.1f})", r)
        return True

    def _approach(self, r: RobotRec, v: Dict[str, Any]) -> Optional[Tuple[float, List[List[float]], Tuple[int, int]]]:
        """Cheapest reachable stand-off cell 0.5-0.9 m from the victim with a clear line to it."""
        view = self._view_for(r)
        cell = self._cell(r.pose[0], r.pose[1])
        blk, extra = robot_costmap(view, r.cfg, RES, cell, self.hazard, clearance_m=CLEARANCE_M)
        dist = dijkstra_costs(blk, cell, extra)
        ys, xs = np.mgrid[0:view.shape[0], 0:view.shape[1]]
        d = np.hypot((xs + 0.5) * RES - v["x"], (ys + 0.5) * RES - v["y"])
        ring = (d >= 0.5) & (d <= 0.9) & np.isfinite(dist)
        walls = view == OCC
        vc = self._cell(v["x"], v["y"])
        walls[max(vc[1] - 3, 0):vc[1] + 4, max(vc[0] - 4, 0):vc[0] + 5] = False    # the body itself
        for k in np.argsort(dist[ring])[:200]:
            goal = (int(xs[ring][k]), int(ys[ring][k]))
            if not line_of_sight(walls, goal, vc):
                continue
            cells = astar(blk, cell, goal, extra)
            if not cells:
                continue
            strict = inflate(view == OCC, (r.cfg.radius_m + SMOOTH_MARGIN_M) / RES)
            cells = simplify(cells, strict)
            path = [[(cx + 0.5) * RES, (cy + 0.5) * RES] for cx, cy in (cells[1:] or cells)]
            return float(dist[goal[1], goal[0]]) * RES, path, goal
        return None

    def _victim_task(self, r: RobotRec) -> bool:
        """True while this ground robot is busy with a victim."""
        v = self._victim(r.victim)
        if r.victim is not None and (v is None or v["state"] not in BUSY):
            r.victim, r.cmd, v = None, None, None
        if v is None:
            if r.cmd is not None and r.cmd["task"] == "GOTO" and r.t - r.last_validate < VALIDATE_EVERY:
                return False
            others = [o for o in self.robots.values()
                      if o is not r and o.cfg.kind == "ground" and not o.failed and o.victim is None]
            best = None
            for c in self.victims:
                if c["state"] != "DETECTED" or r.cooldown.get(c["id"], 0.0) > r.t:
                    continue
                mine = self._approach(r, c)
                if mine is None:
                    continue
                theirs = [a[0] for a in (self._approach(o, c) for o in others
                                         if o.cooldown.get(c["id"], 0.0) <= o.t) if a]
                if theirs and min(theirs) + 1.0 < mine[0]:          # a clearly closer robot takes it
                    continue
                if best is None or mine[0] < best[1][0]:
                    best = (c, mine)
            if best is None:
                return False
            v, plan = best
            v["state"], v["assigned_to"], r.victim = "ASSIGNED", r.name, v["id"]
            r.search_goal = None
            self._goto(r, plan, "CONFIRMING")
            r.victim_limit = r.dist + 2.0 * plan[0] + 25.0      # give up if the route keeps growing
            self._emit("info", f"{r.name} assigned to V{v['id']} ({plan[0]:.1f} m)", r)
            return True
        if v["state"] in ("REACHED", "CONFIRMED"):              # on station, facing the person
            if r.t - r.face_t > 8.0:
                self._release(r, "lost sight of the victim")
                return False
            return True
        if r.dist > r.victim_limit:
            self._release(r, "no practical route for this robot")
            return False
        acked = r.cmd is not None and r.ack == r.cmd["cmd_id"]
        if r.cmd is None or r.cmd["task"] == "WAIT":
            plan = self._approach(r, v)
            if plan is None:
                self._release(r, "no safe route")
                return False
            self._goto(r, plan, "CONFIRMING")
        elif r.cmd["task"] == "FACE":
            if r.t - r.face_t > 8.0:
                self._release(r, "victim not visible from there")
                return False
        elif acked and r.status == "ARRIVED":
            r.cmd_counter += 1
            r.cmd = {"cmd_id": r.cmd_counter, "task": "FACE", "goal": [v["x"], v["y"]], "path": []}
            r.face_t, r.path = r.t, []
        elif acked and (r.status == "BLOCKED" or r.t - r.last_validate > 4.0):
            if r.status == "BLOCKED":
                v["tries"] += 1
                if v["tries"] >= 8:
                    self._release(r, "route keeps getting blocked")
                    return False
            plan = self._approach(r, v)
            if plan is None:
                self._release(r, "no safe route")
                return False
            blk, _ = robot_costmap(self._view_for(r), r.cfg, RES, self._cell(*r.pose[:2]))
            wp = [self._cell(*r.pose[:2])] + [self._cell(px, py) for px, py in r.path]
            if r.status == "BLOCKED" or path_blocked(wp, blk):
                self._goto(r, plan, "CONFIRMING")
            else:
                r.last_validate = r.t
        return True

    def _goto(self, r: RobotRec, plan, state: str) -> None:
        _cost, path, goal = plan
        r.cmd_counter += 1
        r.path, r.goal_cell, r.state, r.last_validate = path, goal, state, r.t
        r.cmd = {"cmd_id": r.cmd_counter, "task": "GOTO",
                 "goal": [(goal[0] + 0.5) * RES, (goal[1] + 0.5) * RES], "path": path}

    # ------------------------------------------------------------------ aerial sweep / faults
    def _aerial_task(self, r: RobotRec) -> None:
        if r.cmd is None:
            r.cmd_counter += 1
            r.path = [list(p) for p in AERIAL_SWEEP]
            r.cmd = {"cmd_id": r.cmd_counter, "task": "GOTO", "goal": r.path[-1], "path": r.path}
            r.state = "SCANNING"
            self._emit("info", f"{r.name} started the aerial victim sweep", r)
        elif r.ack == r.cmd["cmd_id"] and r.status == "ARRIVED" and not r.sweep_done:
            r.sweep_done, r.state, r.path = True, "HOLDING", []
            self._emit("ok", f"{r.name} finished the aerial sweep: {len(self.victims)} victim(s) on the map", r)

    def pending(self) -> int:
        return self.expected - sum(v["state"] == "RESCUED" for v in self.victims)

    def _check_stall(self, t: float) -> None:
        """Honest reporting when the mission stops making progress. This never completes it."""
        known = int(self.smap.known_mask().sum())
        if known - self._grow[1] >= STALL_CELLS:
            self._grow = (t, known)
            self._progress_t = t
        if not self.complete and self.status != "INCOMPLETE" and t - self._progress_t > NO_PROGRESS_S:
            self.status = "INCOMPLETE"
            self._emit("warn", f"MISSION INCOMPLETE: {self.pending()} victim(s) pending. Search continues.")
        elif self.status == "INCOMPLETE" and t - self._progress_t <= NO_PROGRESS_S:
            self.status = "ACTIVE"

    def alert(self, text: str) -> None:
        """Scripted disaster event reported by the director (shown on the dashboard)."""
        with self.lock:
            self._emit("alert", text[:120], disaster=True)

    def start(self) -> None:
        with self.lock:
            if not self.started:
                self.started, self.status = True, "ACTIVE"
                self._emit("alert", "Disaster response started: robots deploying")

    def fail(self, name: str) -> bool:
        """Operator-injected fault: the robot stops and its work goes back to the pool."""
        with self.lock:
            r = self.robots.get(name)
            if r is None or r.failed:
                return False
            if r.victim is not None:
                self._release(r, "robot failed")
            r.failed, r.state, r.goal_cell, r.path = True, "FAILED", None, []
            r.cmd_counter += 1
            r.cmd = {"cmd_id": r.cmd_counter, "task": "WAIT", "goal": None, "path": []}
            self._emit("alert", f"{name} FAILED (injected fault): its tasks are re-allocated", r)
            return True

    def _track_progress(self, r: RobotRec) -> None:
        x, y, _ = r.pose
        if r.anchor is None or math.hypot(x - r.anchor[0], y - r.anchor[1]) > 0.10:
            r.anchor, r.anchor_t = (x, y), r.t
            return
        acked = r.cmd is not None and r.ack == r.cmd["cmd_id"]
        if r.status == "FOLLOWING" and acked and r.t - r.anchor_t > STUCK_SECONDS:
            self._emit("warn", f"{r.name} stuck for {STUCK_SECONDS:.0f}s, re-planning", r)
            self._mark_bad(r)
            r.state, r.cmd = "STUCK", None
            r.anchor, r.anchor_t = (x, y), r.t

    def _mark_bad(self, r: RobotRec) -> None:
        if r.goal_cell is not None:
            r.bad_goals.append((r.goal_cell, r.t))

    def _taken(self, r: RobotRec, include_bad: bool = True) -> List[Tuple[int, int]]:
        out = [o.goal_cell for o in self.robots.values()
               if o is not r and o.goal_cell is not None and o.state == "EXPLORING"]
        r.bad_goals = [(g, t) for g, t in r.bad_goals if r.t - t < BAD_GOAL_SECONDS]
        return out + r.dead_goals + ([g for g, _ in r.bad_goals] if include_bad else [])

    # ------------------------------------------------------------------ decisions
    def _needs_task(self, r: RobotRec, view: np.ndarray, cell: Tuple[int, int]) -> bool:
        if r.cmd is None:
            return True
        acked = r.ack == r.cmd["cmd_id"]
        if r.cmd["task"] == "WAIT":
            return r.t - r.last_done_check > RECHECK_DONE_SECONDS
        if acked and r.status == "ARRIVED":
            self._emit("ok", f"{r.name} reached goal {r.goal_cell}", r)
            return True
        if acked and r.status == "BLOCKED":
            n = r.block_count.get(r.goal_cell, 0) + 1
            r.block_count[r.goal_cell] = n
            self._emit("warn", f"{r.name} blocked on the way to {r.goal_cell} ({n}x), re-planning", r)
            if n >= 2:                      # a new wall in unknown space is normal; repeated blocking is not
                self._mark_bad(r)
            if n >= DEAD_AFTER_BLOCKS and r.goal_cell not in r.dead_goals:
                r.dead_goals.append(r.goal_cell)
            return True
        if acked and r.t - r.last_validate >= VALIDATE_EVERY:
            r.last_validate = r.t
            blk, _ = robot_costmap(view, r.cfg, RES, cell)
            gx, gy = r.goal_cell
            still_frontier = frontier_mask(view)[max(gy - 3, 0):gy + 4, max(gx - 3, 0):gx + 4].any()
            wp = [cell] + [self._cell(px, py) for px, py in r.path]
            if not still_frontier and r.state != "SEARCHING":
                self._emit("info", f"{r.name}: goal {r.goal_cell} already explored, new task", r)
                return True
            if path_blocked(wp, blk):
                self._emit("warn", f"{r.name}: path blocked by new obstacle, re-planning", r)
                return True
        return False

    def _maybe_new_task(self, r: RobotRec) -> None:
        view = self._view_for(r)
        cell = self._cell(r.pose[0], r.pose[1])
        if not self._needs_task(r, view, cell):
            return
        others = self._taken(r, include_bad=False)
        taken = self._taken(r)
        views = {"ground": self.smap.ground_view(), "aerial": self.smap.aerial_view()}
        relaxed = False
        for _attempt in range(8):
            r.last_done_check = r.t
            views["ground"] = view
            a = allocate([(r.name, r.cfg, cell)], views, RES, taken=taken, hazard=self.hazard).get(r.name)
            if a is None and not relaxed and len(taken) > len(others):
                taken, relaxed = list(others), True      # bad goals are de-prioritised, not forbidden forever
                continue
            if a is None:
                break
            blk, extra = robot_costmap(view, r.cfg, RES, cell, self.hazard, clearance_m=CLEARANCE_M)
            cells = astar(blk, cell, a.goal, extra)
            if not cells:
                taken = taken + [a.goal]
                continue
            strict = inflate(view == OCC, (r.cfg.radius_m + SMOOTH_MARGIN_M) / RES)
            cells = simplify(cells, strict)
            r.path = [[(cx + 0.5) * RES, (cy + 0.5) * RES] for cx, cy in cells[1:]]
            r.goal_cell = a.goal
            r.cmd_counter += 1
            r.n_tasks += 1
            gx, gy = (a.goal[0] + 0.5) * RES, (a.goal[1] + 0.5) * RES
            r.cmd = {"cmd_id": r.cmd_counter, "task": "GOTO", "goal": [gx, gy], "path": r.path}
            r.state = "EXPLORING"
            r.last_validate = r.t
            self._emit("info", f"{r.name} -> frontier ({gx:.1f}, {gy:.1f}) size {a.frontier_size}, "
                               f"{a.cost_m:.1f} m", r, goal=[round(gx, 2), round(gy, 2)])
            return
        # no frontier left: keep looking while registered people are missing
        if self.pending() > 0 and self._search_task(r):
            return
        if r.cmd is None or r.cmd["task"] != "WAIT":
            r.cmd_counter += 1
            r.cmd = {"cmd_id": r.cmd_counter, "task": "WAIT", "goal": None, "path": []}
            r.goal_cell, r.path, r.state = None, [], "IDLE"
            self._emit("ok", f"{r.name}: nothing reachable right now", r)

    def _check_complete(self) -> None:
        """The ONLY way to complete: every registered person is RESCUED."""
        if self.complete or self.pending() > 0:
            return
        if self.expected == 0:           # nobody registered: finished when exploration is finished
            ground = [o for o in self.robots.values() if o.cfg.kind == "ground" and not o.failed]
            if not ground or any(o.cmd is None or o.cmd["task"] != "WAIT" for o in ground):
                return
        self.complete, self.status = True, "COMPLETE"
        self.t_complete = max((x.t for x in self.robots.values()), default=0.0)
        self._emit("ok", f"MISSION COMPLETE: {self.expected}/{self.expected} victims rescued, "
                         f"coverage {self.coverage() * 100:.1f}%", mission_complete=True)

    def _response(self, r: RobotRec) -> Dict[str, Any]:
        return dict(r.cmd) if r.cmd else {"cmd_id": 0, "task": "WAIT", "goal": None, "path": []}

    def _log_telemetry(self, r: RobotRec) -> None:
        if r.t - r.last_log_t < 1.0:
            return
        r.last_log_t = r.t
        m = schema.telemetry(r.name, r.pose, r.state, goal=r.cmd.get("goal") if r.cmd else None, t=r.t)
        m.update(status=r.status, coverage=round(self.coverage(), 4), dist=round(r.dist, 2),
                 wall=round(time.time() - self.t_wall0, 2))
        self._tele.write(json.dumps(m) + "\n")
        self._tele.flush()

    # ------------------------------------------------------------------ dashboard
    def snapshot(self) -> Dict[str, Any]:
        with self.lock:
            v = self.smap.display_view()
            rows = ["".join(CHARS[int(c)] for c in row) for row in v]
            return {
                "t": max((x.t for x in self.robots.values()), default=0.0),
                "coverage": round(self.coverage(), 4),
                "complete": self.complete,
                "status": "ACTIVE" if self.status == "STANDBY" and self.start_t is not None else self.status,
                "expected": self.expected, "pending": self.pending(),
                "res": RES, "width_m": self.width_m, "height_m": self.height_m,
                "map": rows,       # rows[0] = south (y=0); chars: u unknown, . free, # occupied, a aerial-free
                "robots": [{"name": o.name, "pose": [round(c, 3) for c in o.pose], "state": o.state,
                            "status": o.status, "color": o.cfg.color, "dist": round(o.dist, 1),
                            "goal": o.cmd.get("goal") if o.cmd else None, "path": o.path,
                            "tasks": o.n_tasks} for o in self.robots.values()],
                "events": self.events[-25:],
                "started": self.started or self.start_t is not None,
                "elapsed": ((self.t_complete if self.complete else max((x.t for x in self.robots.values()), default=0.0)) - self.start_t)
                           if self.start_t is not None else 0.0,
                "victims": [dict(v, seen_by=list(v["seen_by"])) for v in self.victims],
                "danger": [[int(a), int(b)] for b, a in zip(*np.nonzero(self.hazard))],
                "crawl": [[int(a), int(b)] for b, a in zip(*np.nonzero(self.crawl))],
            }

    def reset(self, plan_path: Optional[str] = None):
        with self.lock:
            self.close()
        self.__init__(plan_path or self.plan_path, self.log_dir)
