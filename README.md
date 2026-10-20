# j_okey — warehouse robot dispatcher (FastAPI + VDA5050 + pydantic)

Web application to control a fleet of simulated warehouse robots over
VDA5050-style JSON. The dispatcher is a process-wide singleton with a
prioritized task queue; v0.1 assigns **one order at a time across the fleet**
(serial dispatch — an algorithm simplification, not a design limit).

## Quickstart (local, in-process robots)

```bash
python3 -m venv .venv && .venv/bin/pip install fastapi "uvicorn[standard]" \
    "pydantic>=2,<3" "paho-mqtt>=2.1,<3" python-singleton-metaclasses pytest httpx
.venv/bin/python -m uvicorn server.main:app --port 8501
xdg-open http://localhost:8501
```

Tests (no broker, no ROS, no podman needed):

```bash
.venv/bin/python -m pytest
```

## Quickstart (deployed: podman, one container per robot)

```bash
# one-time: rootless podman socket (Add robot spawns robot pods through it)
systemctl --user enable --now podman.socket
./deploy/run.sh            # dispatcher pod: mosquitto + web server
xdg-open http://localhost:8501   # then press "Add robot"
```

Each robot = **one pod, one container**: a ROS 2 Jazzy node with the MQTT
client embedded in-process (`robot_sim/node.py` + `robot_sim/runtime.py`).
No sidecars. Teardown: `./deploy/teardown.sh`.

## Architecture

```
lib/                     shared domain (pure python + pydantic, no FastAPI) —
│                        used by BOTH the web server and the ROS2 robot nodes
├── models.py            MapGraph/Node/Edge (map/*.json), Task (comparable:
│                        __lt__ = priority desc, FIFO within priority)
├── rpc.py               wire protocol (VDA5050-flavoured, camelCase): Program
│                        of flat parts — rotate/move/wait/grab/drop — and State
├── graph.py             adjacency + Dijkstra
├── world.py             deterministic physics: fixed dt, non-holonomic body
│                        (forward/backward only, 1.5 m/s, infinite accel),
│                        160 deg/s pivot, inelastic infinite-mass border
│                        walls (slide, never bounce), 1 m node-to-wall margin
└── agent.py             RobotAgent: Program executor + drive policy,
                         wait/grab/drop are timed dwells, 5 Hz State emission
server/
├── dispatcher.py        the dispatcher, part of the web server:
│                        metaclass=PyMemoized singleton (keyed on name),
│                        queue.PriorityQueue of comparable Tasks with lazy
│                         deletion, serial assignment, fleet view built only
│                         from incoming States
├── transport.py         Transport ABC — MemoryTransport | MqttTransport
├── main.py              app factory + lifespan (30 Hz sim clock in local mode)
├── api.py               REST routes (thin)
├── robots_factory.py    LocalRobotFactory | PodmanRobotFactory (SIM_MODE env)
└── static/index.html    one-shot UI: example.html replica, AJAX 250 ms,
                         orange route lines, orange action nodes
robot_sim/
├── runtime.py           ROS-free runtime: shared world+agent + embedded MQTT
└── node.py              rclpy shell (params, ~/pose, ~/status topics)
```

The dispatcher's fleet view derives **exclusively from incoming State
messages** — local (MemoryTransport) and deployed (MQTT) robots are
indistinguishable to it. Robots without a state for 2 s count as `offline`.

## API

| Method & path | What it does |
|---|---|
| `GET /api/map` | warehouse graph (nodes, edges, bounds) |
| `GET /api/state` | fleet snapshot: robots, routes, action nodes, queue count |
| `GET /api/queue` | queued tasks in dispatch order |
| `POST /api/tasks` | submit `{node, action?, duration?, priority?}` (flat, one goal node) |
| `DELETE /api/queue/{id}` | drop a queued task |
| `GET /api/tasks` | task history |
| `POST /api/events/spawn` | queue a random task (random priority 0–3, ~25% with a dwell action) |
| `POST /api/events/auto` | `{enabled}` — auto-queue random tasks (dark-factory seed) |
| `POST /api/robots` | add robot (local sim or podman pod, free parking node) |
| `DELETE /api/robots/{serial}` | remove a robot |
| `POST /api/robots/{serial}/orders/cancel` | cancel the robot's active order |

`wait`/`grab`/`drop` actions all dwell for `duration` seconds at the node
(the action is simulated by a timer). Action nodes are painted orange in the
UI, the whole route is drawn as an orange polyline.

## Intentionally out of scope (v0.1)

Parallel orders, node/edge reservations, deadlock avoidance, WASD
teleoperation, battery, persistence. The seams are in place: `Transport`
ABC, `RobotFactory` ABC, fleet dict in the dispatcher.
