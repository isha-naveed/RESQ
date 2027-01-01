# RESQ architecture (v2: with the full disaster environment)

## 1. What RESQ is
A complete simulated disaster response, from the earthquake to the rescue: an intact building is
struck by an earthquake, partly collapses, an alarm sounds, and three heterogeneous robots
(TERRA ground, SERPENT narrow-passage, AERO aerial) deploy, explore, build a shared map, find
victims, coordinate, survive failures and report. Webots is the single source of truth for the world;
the mission server is the single source of truth for the shared map and the decisions.

## 2. Processes
```
Webots world (resq_mission.wbt)                              Browser
 +-- DisasterDirector (supervisor)  --events-->  Mission server (FastAPI)  <--/state, /ws--  live map / dashboard
 +-- TERRA / SERPENT / AERO (resq_robot controller, stdlib only)  <--HTTP commands/scans-->  (grid, frontier, A*, allocation,
 +-- Evaluator / ground truth logging (supervisor)                                             recovery, JSONL logs)
```
* Robots never share a process or global state: they only exchange JSON with the server (schema.py).
* Robot controllers are pure standard library (works with Webots' default python.exe) and never
  block on the network (background thread, newest-message mailbox).
* All decisions run on the robots' simulation time, so Webots fast mode does not change behaviour.

## 3. Disaster Director (core requirement)
One supervisor controller, `disaster_director`, runs a scripted, deterministic, logged timeline.
It is the only component allowed to modify the world. Every action is written to the event log.

| Phase | What the viewer sees/hears | How it is done in Webots | Robots |
|---|---|---|---|
| 0 Calm | intact building, robots parked at base | world starts "intact": collapse pieces hidden below the floor, doors open | idle (mission gate closed) |
| 1 Alarm | siren, flashing red/amber lights, voice "Earthquake detected", on-screen banner | `Speaker` plays a generated siren WAV; PointLight `on`/`color` toggled each step; `Speaker.speak()` or a TTS fallback; `Supervisor.setLabel()` always works | idle |
| 2 Earthquake (about 8 s) | whole building shakes, camera shakes, dust haze | walls/props are static Solids: the supervisor writes small sinusoidal `translation`/`rotation` offsets with an envelope (1-3 cm, 6-10 Hz); `Viewpoint` position jitter; `Fog.visibilityRange` lowered then restored | idle |
| 3 Collapse (about 4 s) | wall sections tilt and fall, debris rains down, blocked doors | kinematic animation: pieces interpolated from "intact" pose to their final recorded pose (gravity-like easing + small bounce); final pose = the post-quake floor plan (same as the ground truth) | idle |
| 4 Aftermath | sirens fade, voice "Rescue robots deploying" | everything is static again, bounding objects are in final place | gate opens: `POST /mission/start` |
| 5 Rescue | robots deploy, explore, map, find victims, coordinate | normal operation | active |
| 6 Aftershock (scripted or dashboard button) | short tremor, a new rubble block closes a corridor | same as phase 2/3 but local; the director refuses to drop anything within 1.2 m of any robot; the server only learns about it through lidar (no cheating) and re-plans | re-plan / re-allocate |
| 7 Completion | "All victims located" jingle + summary banner | label + Speaker | idle |

Realism and limits (to state honestly in the report):
* Webots has no structural/fracture physics. The earthquake and collapse are staged kinematically, so they
  are repeatable and give an exact ground truth; they are not a structural simulation.
* Robot physics and sensors are never touched by an effect: the shaking and collapse finish BEFORE the
  robots are released (phase 4); afterwards every moved object is static again. The aftershock is local,
  keeps a safety distance, and only teleports objects into free floor.
* Dust is a fog change (no particle system). Sound needs speakers on the demo machine; the voice has two
  fallbacks (offline TTS on Windows, or the on-screen banner), so the demo never depends on audio.
* Dynamic obstacles / blocked paths / danger zones: rubble that the lidar sees is an obstacle for all
  ground robots; danger zones are floor markings (camera) that raise ground-robot path cost and are
  flown over by AERO.

## 4. Robots
* One controller codebase, `resq_robot`, configured per robot (sensors, speed, footprint).
* TERRA: Surveyor SRV-1 + Lidar/GPS/Compass (verified in Webots). Pose = GPS + Compass, no SLAM.
* SERPENT: small custom body, same controller (Batch 3; narrow-passage role decided there).
* AERO: kinematic flyer (fixed altitude, supervisor-driven pose), lidar above rubble height (Batch 3).
* Victim detection: OpenCV colour segmentation + lidar range -> world position (Batch 3).

## 5. Roadmap (today is Sun 20 Dec; class demo Wed 23 Dec morning)
| Batch | Content | When |
|---|---|---|
| 1 | TERRA Lidar/GPS/Compass | DONE (verified in Webots) |
| 2 | resq_robot controller, mission server, TERRA autonomous exploration, JSONL logs, live map | BUILT, tested offline; Webots run next |
| 3 | AERO + SERPENT (same controller), victim detection and localisation, 3-robot allocation | Mon morning/afternoon |
| 4 | Disaster Director v1 (alarm, shake, collapse animation, mission gate, aftershock obstacle, banner/voice) | Mon evening |
| 5 | Fault injection + reassignment, dashboard events, 1-vs-3 runs, backup video | Tue |
| Tue night | Rehearsal only, no new features | |
| After 23 Dec | Evaluation runs (3 per config), charts, report, extra polish (fire/gas hazards, replay) | |
If time runs short the cut order is: aftershock, voice (banner stays), SERPENT custom body (second small
ground robot), never the shared-map mission itself.
