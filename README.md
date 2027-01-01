
# RESQ-MAP

### Failure-Aware Cooperative Multi-Robot Exploration and Victim Localization

**Explore • Detect • Coordinate • Recover**

RESQ-MAP is a software-based multi-robot search-and-rescue simulation designed for earthquake and collapsed-building scenarios. It brings together three specialized robots to explore a disaster environment, build a shared map, identify and localize victims, and coordinate mission activities through a central mission-management system.

## Project Overview

In disaster environments, blocked passages, unknown layouts, and unavailable robots can make search operations difficult. RESQ-MAP explores how cooperative robots can support search-and-rescue operations through shared mapping, autonomous exploration, intelligent task allocation, victim localization, and failure-aware mission coordination.

The system is developed using **Webots and Python**, with a FastAPI-based mission server and a browser-based command dashboard.

## Robot Team

| Robot | Role |
|---|---|
| **TERRA** | Tracked ground rover for exploration, navigation, and victim confirmation. |
| **SERPENT** | Snake-like robot designed to access narrow and constrained passages. |
| **AERO** | Aerial robot for overhead exploration and victim-search support. |

The robots contribute different capabilities to a coordinated search mission.

## Key Features

- **Cooperative multi-robot exploration:** Multiple robots explore the disaster environment as part of one mission.
- **Shared occupancy-grid mapping:** Exploration information contributes to a common environment map.
- **Frontier-based exploration:** Unknown regions are identified through frontier detection and clustering.
- **Obstacle-aware path planning:** A* and Dijkstra-based planning support navigation and route-cost calculation.
- **Utility-based task allocation:** Greedy utility-based allocation considers frontier information gain and robot travel cost.
- **Victim detection and localization:** Camera-based detections are registered with estimated world coordinates.
- **Victim confirmation and rescue tracking:** The mission system manages victim states from detection through confirmation and rescue.
- **Failure-aware mission coordination:** Robot availability and unfinished tasks are managed so mission work can continue.
- **Live command dashboard:** A browser interface displays the shared map, robot status, victim information, alerts, and mission progress.
- **Mission telemetry and event logs:** Robot activity and mission events are recorded for monitoring and analysis.

## System Architecture

```text
                 WEBOTS SIMULATION
          ┌─────────┬─────────┬─────────┐
          │  TERRA  │ SERPENT │  AERO   │
          └────┬────┴────┬────┴────┬────┘
               │         │         │
               └─────────┼─────────┘
                         │
                  Robot Messages
                         │
                  ┌──────▼──────┐
                  │  RESQ Brain │
                  │ Mission     │
                  │ Management  │
                  └──────┬──────┘
                         │
          ┌──────────────┼──────────────┐
          │              │              │
       Shared Map     Planning     Victim System
          │              │              │
          └──────────────┼──────────────┘
                         │
                  FastAPI Server
                         │
                   Web Dashboard
```

## Core Algorithms and Modules

| Module | Responsibility |
|---|---|
| `resq/grid.py` | Occupancy grids and shared mapping |
| `resq/frontier.py` | Frontier detection and clustering |
| `resq/planning.py` | A*, Dijkstra, obstacle inflation, and path simplification |
| `resq/allocator.py` | Greedy utility-based task allocation and robot-specific cost maps |
| `resq/floorplan.py` | Floor-plan processing and Webots world generation |
| `server/mission.py` | Mission coordination, victim management, coverage, and telemetry |
| `server/app.py` | FastAPI application and dashboard/WebSocket endpoints |

## Technology Stack

- **Simulation:** Webots R2025a
- **Programming:** Python 3.12
- **Backend:** FastAPI, Uvicorn
- **Frontend:** HTML, CSS, JavaScript
- **Numerical Computing:** NumPy
- **Testing:** Pytest
- **Mapping:** Occupancy Grid Mapping
- **Exploration:** Frontier-Based Exploration
- **Path Planning:** A*, Dijkstra
- **Task Allocation:** Greedy Utility-Based Allocation

## Project Structure

```text
RESQ-MAP/
├── controllers/
│   ├── aero_controller/
│   ├── disaster_director/
│   ├── quake_director/
│   ├── resq_robot/
│   ├── terra_controller/
│   └── ...
├── docs/
├── floorplans/
├── protos/
├── resq/
├── scripts/
├── server/
│   └── static/
│       └── index.html
├── tests/
├── worlds/
├── .gitignore
├── PROGRESS.md
├── README.md
├── requirements.txt
└── RUN_WINDOWS.md
```

## Installation and Setup

### Requirements

- Windows
- Webots R2025a
- Python 3.12
- Git

### 1. Clone the repository

```powershell
git clone https://github.com/isha-naveed/RESQ.git
cd RESQ
```

> **Note:** This repository is private. You need repository access to clone and run the project.

### 2. Create and activate the virtual environment

```powershell
py -3.12 -m venv resq-env
.\resq-env\Scripts\activate
```

### 3. Install dependencies

```powershell
python -m pip install -r requirements.txt
```

### 4. Run the tests

```powershell
python -m pytest tests -q
```

## Running RESQ-MAP

### 1. Start the mission server

```powershell
python -m uvicorn server.app:app --host 127.0.0.1 --port 8000
```

### 2. Open the dashboard

Visit:

`http://127.0.0.1:8000`

### 3. Launch the Webots simulation

1. Open Webots.
2. Open `worlds/resq_quake.wbt`.
3. Press **Play**.
4. Monitor the mission through the browser dashboard.

For detailed Windows setup instructions, see [RUN_WINDOWS.md](RUN_WINDOWS.md).

## Demonstration Results

In the recorded demonstration run, RESQ-MAP achieved:

| Metric | Observed result |
|---|---:|
| Victims detected | 4 / 4 |
| Victims confirmed and rescued | 4 / 4 |
| Exploration coverage | 98.6% |
| Total robot distance | 228 m |
| Simulation mission time | 05:05 |

The demonstration showcases cooperative robot activity, shared-map updates, victim tracking, mission telemetry, and the command dashboard.

## Demo Video

**Watch Demo:** [RESQ-MAP Demonstration Video](https://youtu.be/nnHtXcaxtXU)

**Video Duration:** 5 minutes 35 seconds

**Platform:** YouTube (Unlisted)

## Testing

The project includes automated tests covering:

- Core mapping and planning functionality
- Frontier detection and task allocation
- Mission management and victim workflows
- Robot and sensor integration
- Demonstration-related functionality

The current project test suite has recorded **53 passing tests**.

## Project Objectives

RESQ-MAP brings together the following research and engineering objectives:

1. Develop a cooperative multi-robot exploration system.
2. Maintain a shared representation of an unknown disaster environment.
3. Coordinate exploration using frontier-based methods and utility-based allocation.
4. Detect, localize, confirm, and track victims.
5. Support mission continuity through failure-aware coordination.
6. Provide an integrated 3D simulation and 2D monitoring dashboard.
7. Evaluate mission performance using exploration coverage, mission time, victim outcomes, and robot activity.

## Project Information

- **Project Name:** RESQ-MAP
- **Project Title:** Failure-Aware Cooperative Multi-Robot Exploration and Victim Localization
- **Team:** ROBONOVA
- **Program:** BS Artificial Intelligence
- **Section:** 7th-1M
- **University:** The Islamia University of Bahawalpur (IUB)
- **Department:** Artificial Intelligence
- **Course:** Robotics
- **Supervisor:** Sir Muzammil Ur Rehman
- **Project Initiation:** Isha Naveed

## Project Team & Leadership

- **Isha Naveed — Project Leader & Lead Developer**
- Sana Tahir
- Nida Sheraz
- Mubeen Bajwa
- Muhammad Ahmad
- Hussnain Zahid
- Nouman Ahmad

---

**RESQ-MAP — Smarter Search. Safer Rescue.**
