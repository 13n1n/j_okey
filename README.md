# j_okey - warehouse robot simulation (ROS 2 Jazzy + VDA5050 + Web GUI)

Test assignment: a warehouse map, robot simulators, and an order orchestrator
controlling a fleet. Each robot is a separate pod running ROS 2 Jazzy nodes;
the dispatcher (mosquitto + orchestrator + web GUI) talks to robots over
VDA5050-style MQTT.

## Quickstart (Ubuntu 24.04 + podman)

```bash
# one-time: rootless podman socket (needed for spawning robots from the GUI)
systemctl --user enable --now podman.socket

./deploy/run.sh          # builds images, starts dispatcher pod + 1 robot
xdg-open http://localhost:8501
```

Teardown: `./deploy/teardown.sh`. Hardcore stress-test map: `MAP=hardcore ./deploy/run.sh`.

Run unit tests (host python + pytest, no ROS needed):

```bash
python3 -m pytest
```

## What you get

- **Maps** (`map/*.json`): walls + navigation nodes + allowed edges -
  `normal`, `hardcore` (stress test) and `archive` (tape storage scenario:
  10 shelves, 3 recorders; switch via the GUI dropdown, it wipes the fleet
  and files and spawns a fresh robot).
- **Robot simulator** (`robot_sim/`): ROS 2 node with differential-drive-ish
  kinematics: rotates at 90 deg/s, drives 1.2 m/s, follows order polylines,
  reports pose/status, accepts orders, instant actions and `cmd_vel`.
  Minimal physics: wall or robot contact = stop + error report.
- **VDA5050 bridge** (`vda_bridge/`): ROS 2 node pairing each robot with the
  MQTT broker (`uagv/v2.0/...` topics, JSON payloads, Last Will for
  offline detection).
- **Orchestrator** (`orchestrator/`): master control. Dark-workshop mode on
  the archive map, BFS routing with sliding claim windows (2-leg, renewed
  as robots advance, released behind) so robots work in parallel, yield at
  contested nodes and reroute via junction branches instead of blocking on
  full-route locks; blocks the graph around stuck robots, collision watch,
  order rate limiting, robot lifecycle, idle->park after 5 s, and a **tape
  archive engine** (see docs/storage.md): console file ops become robot
  fetch/return missions.
- **GUI** (`gui/`): FastAPI + WebSockets + Canvas at 40 Hz. Tabs: **map**
  (coordinate axes; robots are eyeballs whose pupil points along heading;
  shelves show tape counts; click a robot or table row to select),
  **system** (all containers: pod/state/uptime from podman + CPU/MEM of
  each application process and the 1 CPU / 128 MB robot limits) and
  **console** (multi-terminal tape console, see docs/storage.md). Fleet
  view: queue count, spawn event / play-pause, Add robot (funny unique
  names), maps dropdown. Inspector: W/S/A/D manual teleoperation (hold to
  drive), stop/resume, fault injection, remove (with task-wipe warning).

## Layout

| Path | What it is |
|---|---|
| `common/` | shared pure-python: map graph, VDA5050 codec, name generator |
| `robot_sim/` | robot kinematics + ROS 2 node |
| `vda_bridge/` | ROS 2 <-> MQTT gateway node |
| `orchestrator/` | dispatcher, planner, fleet state |
| `gui/` | FastAPI/WebSocket server + canvas front-end |
| `deploy/` | Containerfiles, mosquitto config, run/spawn scripts |
| `tests/` | pytest suite (44 tests) |
| `docs/` | per-part documentation |

## Docs

- [docs/architecture.md](docs/architecture.md) - pods, networks, data flow
- [docs/vda5050.md](docs/vda5050.md) - implemented VDA5050 subset + deviations
- [docs/ros2-interface.md](docs/ros2-interface.md) - ROS 2 topics, params, no-colcon trick
- [docs/storage.md](docs/storage.md) - tape archive, console, queue mode, events
- [docs/running.md](docs/running.md) - running, tests, troubleshooting
- [docs/limitations.md](docs/limitations.md) - what is intentionally missing

Assessor notes: [COMMENT.md](COMMENT.md)
