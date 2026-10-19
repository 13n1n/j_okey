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

- **Map** (`map/*.json`): walls + navigation nodes + allowed edges (two maps:
  `normal` and `hardcore`). Node types: `path`, `target`, `parking`.
- **Robot simulator** (`robot_sim/`): ROS 2 node with differential-drive-ish
  kinematics: rotates at 45 deg/s, drives 0.6 m/s, follows order polylines,
  reports pose/status, accepts orders, instant actions and `cmd_vel`.
  Minimal physics: wall or robot contact = stop + error report.
- **VDA5050 bridge** (`vda_bridge/`): ROS 2 node pairing each robot with the
  MQTT broker (`uagv/v2.0/...` topics, JSON payloads, Last Will for
  offline detection).
- **Orchestrator** (`orchestrator/`): master control. Dark-workshop mode
  (random far targets keep all robots moving), BFS routing with node/edge
  reservations so routes never overlap, blocks the graph around stuck/offline
  robots, collision watch (proximity -> both stop, one backs off), order rate
  limiting, robot lifecycle (spawn on free parking / kill + task wipe).
- **GUI** (`gui/`): FastAPI + WebSockets + Canvas. Tabs: **map** (live map
  with coordinate axes; robots are eyeballs whose pupil points along
  heading; click a robot or table row to select) and **system** (all
  containers: pod/state/uptime from podman + CPU/MEM of each application
  process and the 1 CPU / 128 MB robot limits). Inspector: manual
  teleoperation with W/S/A/D keys (hold to drive, 0.5 s quantum per press),
  stop/resume, fault injection, remove (with task-wipe warning). No
  selection: fleet table (active / idle / with task / manual / stuck /
  offline) and an Add-robot button with funny unique names. Updates are
  seamless: 10 Hz WebSocket snapshots, canvas redraw per frame, no page
  reloads.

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
- [docs/running.md](docs/running.md) - running, tests, troubleshooting
- [docs/limitations.md](docs/limitations.md) - what is intentionally missing

Assessor notes: [COMMENT.md](COMMENT.md)
