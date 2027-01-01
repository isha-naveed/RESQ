# RESQ progress record (single source of truth)
Last updated: 2026-12-19. Deadline: prototype ready Tuesday 22 Dec night (class demo Wed 23 Dec morning).
Status words: VERIFIED = checked inside Webots; TESTED = unit-tested offline only; BUILT = code exists, not checked; TODO.

## Decisions (locked)
- Webots R2025a, Python 3.12 venv (Webots Preferences > Python command must point to resq-env\Scripts\python.exe once numpy/opencv are needed)
- TERRA = Webots Surveyor SRV-1 (local PROTO) + Lidar/GPS/Compass in extensionSlot. Pose = GPS + Compass (no SLAM; state in report).
- Robot controllers are pure Python and talk to the mission server; supervisor TRUE is for ground truth/logging only.
- Open design point: Surveyor is 0.12 m, so the "TERRA cannot pass a 0.5 m gap" story is NOT physically true. Plan: rubble blocks all ground robots; SERPENT's advantage is decided in Batch 3.

## Done
| Item | Status |
|---|---|
| grid, A*, frontier, allocator, floor plan -> world generator, offline sim (13 tests) | TESTED (offline) |
| Surveyor PROTO + textures load in Webots, world loads | VERIFIED |
| TERRA forward/reverse 0.59 m, left +82.4 deg, right -82.4 deg at 0.2 / 0.05 m/s | VERIFIED |
| TERRA IR sensors: ds0 front, ds2 rear react at wall (value rises when closer) | VERIFIED |

## Batch 1 (this drop): TERRA Lidar + GPS + Compass
| Item | Status |
|---|---|
| world generator `--terra` -> worlds/resq_v1.wbt (TERRA at base, sensors in extensionSlot) | BUILT + structure TESTED |
| controllers/terra_sensor_check (GPS/Compass/Lidar vs ground truth, picks lidar ray convention) | logic TESTED with a mock; **Webots run pending** |
| tests/test_sensors.py (11 tests, 24 total pass) | TESTED |

## Next batches
- Batch 2: terra_controller (final): lidar+pose -> JSON scan/telemetry, background-thread client; mission_server (FastAPI+WS) wiring grid/frontier/A*/allocator; TERRA explores autonomously; JSONL log.
- Batch 3: SERPENT (custom small robot, same controller code) + AERO (supervisor-driven kinematic) + victim detection (OpenCV colour) + allocation across 3 robots.
- Batch 4: dashboard (2D map, robot status, alerts), fault injection + reassignment, 1-vs-3 comparison runs.
- Tuesday: rehearsal, backup demo video, no new features.
