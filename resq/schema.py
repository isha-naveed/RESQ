"""Robot configurations and the JSON message contract.

ONE controller codebase drives all three robots; only the config differs.
Everything that crosses a process boundary (robot <-> server <-> dashboard)
is a plain dict produced by the helpers below, so modules can be built and
tested independently.
"""
from __future__ import annotations

import json
import time
from dataclasses import dataclass, asdict
from typing import Any, Dict, List, Optional, Sequence


@dataclass(frozen=True)
class RobotConfig:
    name: str
    kind: str                # "ground" or "aerial"
    radius_m: float          # planning footprint (inflation radius)
    max_speed: float         # m/s
    lidar_range: float       # m
    lidar_height_m: float    # sensor height above floor (aerial sees walls only)
    n_beams: int
    victim_range: float      # m, camera detection range
    color: str               # dashboard colour


TERRA = RobotConfig("TERRA", "ground", 0.32, 0.60, 6.0, 0.30, 90, 4.0, "#FF6B2C")
SERPENT = RobotConfig("SERPENT", "ground", 0.12, 0.40, 4.0, 0.10, 90, 3.0, "#14B8A6")
AERO = RobotConfig("AERO", "aerial", 0.25, 1.20, 8.0, 2.00, 90, 6.0, "#38BDF8")

CONFIGS: Dict[str, RobotConfig] = {c.name: c for c in (TERRA, SERPENT, AERO)}

# What is ACTUALLY simulated in Webots (verified hardware). CONFIGS above is the original design /
# offline-sim reference. TERRA = Surveyor SRV-1: ~0.12 x 0.08 m, so footprint radius = half-diagonal
# 0.07 + 0.05 safety margin; lidar sits at z = 0.10 m; cruise speed limited for stable physics.
TERRA_LIVE = RobotConfig("TERRA", "ground", 0.12, 0.40, 6.0, 0.10, 90, 4.0, "#FF6B2C")
# SERPENT = compact custom body (0.20 x 0.10 m), same controller as TERRA.
SERPENT_LIVE = RobotConfig("SERPENT", "ground", 0.10, 0.35, 4.0, 0.07, 90, 3.0, "#14B8A6")
LIVE_CONFIGS: Dict[str, RobotConfig] = {"TERRA": TERRA_LIVE, "SERPENT": SERPENT_LIVE}


def live_config(name: str) -> RobotConfig:
    """Config used by the mission server: live (Webots-verified) if available, else design reference."""
    return LIVE_CONFIGS.get(name) or CONFIGS[name]

# Robot states (finite state machine used by controller, server and dashboard)
STATES = ("SEARCHING", "ASSISTING", "IDLE", "EXPLORING", "INSPECTING", "STUCK", "FAILED", "RECOVERING")


def _msg(kind: str, **fields: Any) -> Dict[str, Any]:
    d = {"type": kind, "t": fields.pop("t", time.time())}
    d.update(fields)
    return d


def telemetry(robot: str, pose: Sequence[float], state: str = "IDLE",
              goal: Optional[Sequence[float]] = None,
              path: Optional[List[Sequence[float]]] = None, t: Optional[float] = None):
    """Robot -> server, ~5 Hz. pose = (x, y, theta) in world metres/radians."""
    return _msg("telemetry", t=t if t is not None else time.time(), robot=robot,
                pose=[float(v) for v in pose], state=state,
                goal=list(goal) if goal else None, path=path)


def scan(robot: str, pose: Sequence[float], angles: Sequence[float],
         ranges: Sequence[float], max_range: float, t: Optional[float] = None):
    """Robot -> server. Lidar sweep, angles relative to robot heading."""
    clean = [None if (r is None or r != r or r == float("inf")) else float(r) for r in ranges]
    return _msg("scan", t=t if t is not None else time.time(), robot=robot,
                pose=[float(v) for v in pose], angles=[float(a) for a in angles],
                ranges=clean, max_range=float(max_range))


def victim_report(robot: str, victim_xy: Sequence[float], confidence: float, t: Optional[float] = None):
    """Robot -> server. Estimated victim position in world frame."""
    return _msg("victim", t=t if t is not None else time.time(), robot=robot,
                xy=[float(victim_xy[0]), float(victim_xy[1])], confidence=float(confidence))


def command(robot: str, goal_xy: Sequence[float], path_xy: List[Sequence[float]], task: str = "EXPLORE"):
    """Server -> robot. A task with a planned route (world coordinates)."""
    return _msg("command", robot=robot, task=task, goal=list(goal_xy),
                path=[[float(a), float(b)] for a, b in path_xy])


def event(level: str, text: str, robot: Optional[str] = None, t: Optional[float] = None):
    """Server -> dashboard (and log). level in info|warn|alert|ok."""
    return _msg("event", t=t if t is not None else time.time(), level=level, text=text, robot=robot)


def dumps(m: Dict[str, Any]) -> str:
    return json.dumps(m, separators=(",", ":"))


def config_dict(cfg: RobotConfig) -> Dict[str, Any]:
    return asdict(cfg)
