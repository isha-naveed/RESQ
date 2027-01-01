# RESQ demo guide

## Run (two steps)
1. PowerShell in D:\RESQ: `.\scripts\start_server.ps1` then open http://127.0.0.1:8000
2. Webots: File > Open World > `worlds\resq_quake.wbt`, press Play. The director starts everything.

To replay: press Webots reset/reload (Ctrl+Shift+R). The director resets the server itself.
Backup demo (Batch 2, TERRA only): restart the server and open `worlds\resq_mission.wbt`.

## What is real, what is staged
| Component | Type |
|---|---|
| TERRA, SERPENT driving, wheels/tracks, collisions | Webots physics |
| LiDAR mapping, frontier exploration, A*, task allocation, live dashboard | Real, from live sensor data |
| Robot position | Webots GPS + Compass (no SLAM) |
| Victim detection and position | Webots built-in camera object recognition (simulator-provided, not YOLO / not a trained model) |
| Victim confirmation | A ground robot's own camera must see the victim from <= 1.3 m |
| AERO | Supervisor-controlled kinematic flight, not drone physics. Camera detection is real |
| Low opening into room C | Known from the building survey: the planner forbids TERRA and keeps it open for SERPENT. Not sensed |
| Hazard zones, building outline | Known from the floor plan (planning cost / boundary) |
| Earthquake, collapse, lights, siren, voice | Staged animation by the Disaster Director |
| Aftershock block | Animated drop of a real obstacle; robots learn of it only through LiDAR |
| "Rescued" | Confirming robot stays 5 s on station, still seeing the victim. No physical extraction is simulated |
| "Inject fault" button | Operator-injected fault: the robot stops and its victim task is re-allocated |

## Visual world: worlds/resq_city.wbt
Same floor plan, controllers, devices and mission as `resq_demo.wbt`, with a city block, textured and
broken walls, furniture, human-shaped victims, detailed robot bodies and staged smoke.
`resq_demo.wbt` stays as the lighter backup.

Camera keys (click the 3D window first): 1 city, 2 isometric, 3 interior cutaway, 4 top-down,
5 follow TERRA, 6 follow SERPENT, 7 follow AERO.

* Furniture and walls are real obstacles (bounding boxes). City, crown bricks, rugs, pictures, smoke and
  robot body details are visual only.
* Outer north/west walls are full height; the other walls are cut to 1.0 m so the inside is visible.
* The dashboard has no battery or health data: it says "not simulated".

## Earthquake world: worlds/resq_quake.wbt (main demo)
Timeline: intact building with roof (0-4 s), inside view (4-8 s), tremor (8 s), main shock (11-19 s),
dust settles, robots deployed (25 s). Camera keys 1-7. First load downloads Webots' own models
(needs internet once).

Mission rules: 4 people are on the occupancy register (their positions are unknown to the robots).
Each goes DETECTED, ASSIGNED, EN ROUTE, REACHED, CONFIRMED (robot's own camera within 1.3 m),
RESCUED (robot stays on station 5 s, still seeing them; physical extraction is NOT simulated).
MISSION COMPLETE only when all 4 are RESCUED; otherwise MISSION INCOMPLETE with the pending count.
The collapse is scripted animation, not structural physics.

## 30-second script
"An earthquake damages the building. AERO surveys from above and reports possible victims.
TERRA and SERPENT build a shared map from LiDAR; the server sends the best robot to confirm each
victim. SERPENT alone uses the low opening into the blocked room. When an aftershock drops debris,
robots see it with LiDAR and re-plan."

## Likely questions
* Is this AI? Autonomy and decision making: frontier exploration, A* planning, utility-based task
  allocation, re-planning. No trained neural network is used in this prototype.
* Is SERPENT a snake robot? No: a compact two-wheel body. The segments are visual.
* Coverage is measured against the simulator's ground truth and is used only for reporting.
* When does the mission end? Only when every registered person is RESCUED. If progress stops, the
  dashboard says MISSION INCOMPLETE with the pending count and the robots keep searching.
