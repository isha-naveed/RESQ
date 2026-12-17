# RESQ  -  Multi-Robot Disaster Exploration and Victim Localization

Webots + Python. One floor-plan text file is the single source of truth for the world AND the
ground truth used by evaluation. One controller codebase will drive all three robots (config only differs).

## Setup (Windows)
    py -3.12 -m venv resq-env
    resq-env\Scripts\activate
    pip install -r requirements.txt
    python -m pytest -q                      # 13 tests, ~10 s: brain logic is verified without Webots

## Generate the Webots world
    python -m resq.floorplan floorplans/resq_v0.txt --out worlds/resq_v0.wbt --gt worlds/resq_v0_gt.json --webots-version R2025a
`--webots-version` must match the version in Webots' Help > About (e.g. R2025a). Then open `worlds/resq_v0.wbt` in Webots.
Edit `floorplans/resq_v0.txt` (1 char = 0.5 m) and re-run the command to change the building.

## What is here
| path | what |
|---|---|
| `resq/schema.py` | robot configs (TERRA / SERPENT / AERO) + JSON message contract |
| `resq/grid.py` | log-odds occupancy grid; two-layer SharedMap (ground + aerial) |
| `resq/planning.py` | inflation, A*, Dijkstra cost fields, path simplification |
| `resq/frontier.py` | frontier detection and clustering |
| `resq/allocator.py` | greedy utility allocation, per-robot cost maps (capability-aware) |
| `resq/floorplan.py` | ASCII plan -> .wbt world + ground-truth JSON |
| `resq/offline_sim.py` | headless stand-in used ONLY to sanity-check the algorithms |
| `docs/` | floor-plan preview, offline coverage curves |

## Honest notes
* `offline_sim.py` has no physics or sensor noise. Its numbers are NOT evaluation data; the report
  must use Webots runs.
* Pose comes from simulator ground truth (GPS/compass); no SLAM. State this in the report.
* AERO is moved kinematically at fixed altitude (abstraction); its lidar sits above rubble height,
  so it sees walls only and writes to the separate aerial layer.

## Next modules (in order)
1. Robot PROTOs (TERRA / SERPENT / AERO) + one configurable controller
2. Mission server (FastAPI + WebSocket) around the modules above
3. Dashboard page (2D map, robot status, alerts) beside the Webots window
4. Victim detection (OpenCV colour) -> world coordinates; fault injection; reassignment
