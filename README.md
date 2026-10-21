# j_okey — warehouse robot dispatcher (FastAPI + VDA5050 + pydantic)

Web application to control a fleet of warehouse robots over VDA5050-style
JSON. Robots are simulated only in their own containers (ROS 2 Jazzy nodes);
the server never simulates anything — it sends programs over MQTT, gathers
telemetry and renders each robot's last reported position on the map.
Prioritized task queue; tasks are handed to any connected idle robot as
soon as work arrives or a robot reports idle.

## Quickstart (deployed: podman compose, one container per robot)

```bash
# one-time: rootless podman socket (Add robot spawns containers through it)
systemctl --user enable --now podman.socket
podman compose --profile robot build   # dispatch + robot images
podman compose up -d                   # mosquitto + web server
xdg-open http://localhost:8501         # then press "Add robot"
```

Each robot = one container, labelled `j_okey=1`, started by the server
itself through the mounted podman socket (`robot_sim/node.py` +
`robot_sim/runtime.py`, MQTT client embedded in-process). No sidecars.
Teardown: just `podman compose down --remove-orphans` — on any closing
signal (SIGINT/SIGTERM) the server removes every robot pod it spawned
(label sweep via the podman socket). Manual fallback:
`podman rm -f $(podman ps -aq --filter label=j_okey=1)`.

Tests (no broker, no ROS, no podman needed — out-of-scope interfaces are
mocked: fake broker client, echoed program acceptance, fake factory):

```bash
uv sync                # deps + dev tools from the committed uv.lock
uv run pytest
```

## Architecture

```
lib/                     shared domain (pure python + pydantic, no FastAPI) —
│                        used by BOTH the web server and the ROS2 robot nodes
├── models.py            MapGraph: Node/Edge (edges own their nodes; the
│                        nodes list is derived), traffic-aware Dijkstra
│                        (edges touching any current robot's program path
│                        cost inf -> PathNotFound) + Task (comparable:
│                        __lt__ = priority desc, FIFO)
├── rpc.py               wire protocol (VDA5050-flavoured, camelCase): Program
│                        of flat parts — rotate/move/wait/grab/drop — and State
├── world.py             deterministic robot-side physics: fixed dt,
│                        non-holonomic body (forward/backward only, 1.5 m/s,
│                        infinite accel), 160 deg/s pivot, inelastic
│                        infinite-mass border walls (slide, never bounce)
└── agent.py             RobotAgent: Program executor + drive policy,
                          wait/grab/drop are timed dwells, 15 Hz State emission
server/
├── dispatcher.py        the dispatcher, part of the web server:
│                        metaclass=PyMemoizedSafe singleton (lib/singleton.py,
│                        thread-safe memoization keyed on name),
│                        journal of every task + queue.PriorityQueue of
│                        comparable Tasks with lazy deletion, event-driven
│                        assignment (on task submit or incoming idle State),
│                        task dependencies (ref) with state inheritance,
│                        traffic-blocked tasks re-enqueued, fleet view built
│                        only from incoming States (the fleet itself is the
│                        robots dict on the MapGraph)
├── transport.py         connect_broker (the one shared MQTT client) +
│                        abstract MqttTransport: a per-robot wire over it
│                        (<topic>/state subscription with its own callback,
│                        <topic>/program publishing)
├── robot.py             Robot(MqttTransport, RobotRecord): one dispatcher-side
│                        robot — record + wire mixin, `status` property,
│                        remaining_route(); registered/unregistered by the
│                        Dispatcher (register/remove_robot)
├── main.py              app factory (static UI) + lifespan: on any closing
│                        signal (SIGINT/SIGTERM -> uvicorn) the spawned pods
│                        are removed before the server exits (graceful exit);
│                        no app.state — the dispatcher singleton realizes
│                        itself lazily
├── api.py               REST routes (thin): module MAP singleton + memoized
│                        dispatcher dependency
├── robots_factory.py    PodmanRobotFactory: one labelled container per robot
│                        (capped: 1 CPU, 128 MB RAM), started through the
│                        podman socket; destroy -> rm -f; stats() -> pod
│                        statistics page data; cleanup() -> graceful-exit
│                        label sweep (containers + emptied pods, running
│                        pods — the server's own — spared)
└── static/index.html    one-shot UI: example.html replica, AJAX 33 ms
                          (DOM refreshed ~4 Hz), orange route lines, orange
                          action nodes, robots drawn at their last reported
                          pose (no interpolation), "stats" page: per-pod
                          table (CPU/RAM free, uptime green / downtime
                          orange) replacing the map area
robot_sim/
├── runtime.py           ROS-free runtime: shared world+agent + embedded MQTT
│                        + restart checkpoint (pose/rotation/program progress,
│                        15 Hz, container-local — a restarted container resumes
│                        its task or idles from the last pose)
└── node.py              rclpy shell (params, ~/pose, ~/status topics)
deploy: Containerfile (dispatch | robot build targets), compose.yaml,
mosquitto.conf — all at repo root
```

The dispatcher's fleet view derives **exclusively from incoming State
messages** — robots are `offline` until their first telemetry, and 2 s
without a state counts as `offline` again.

## API

| Method & path | What it does |
|---|---|
| `GET /api/map` | warehouse graph (nodes, edges, bounds) |
| `GET /api/state` | fleet snapshot: robots, routes, action nodes, queue count |
| `GET /api/stats` | per-pod statistics: cpuFreePct, ramFreePct, uptime (down when not running) |
| `GET /api/queue` | queued tasks in dispatch order |
| `POST /api/tasks` | submit `{node, action?, duration?, priority?, ref?}` — `ref` = predecessor task ids, all `done` before this one routes (failed/cancelled inherited from them) |
| `DELETE /api/queue/{id}` | drop a queued task |
| `GET /api/tasks` | task history |
| `POST /api/events/spawn` | queue a random task (random priority 0–3, ~25% with a dwell action) |
| `POST /api/events/auto` | `{enabled}` — auto-queue random tasks (dark-factory seed) |
| `POST /api/robots` | add robot (spawns a labelled container on a free parking node) |
| `DELETE /api/robots/{serial}` | remove a robot |
| `POST /api/robots/{serial}/orders/cancel` | cancel the robot's active order |

`wait`/`grab`/`drop` actions all dwell for `duration` seconds at the node
(the action is simulated by a timer on the robot). Action nodes are painted
orange in the UI, the whole route is drawn as an orange polyline.

## Intentionally out of scope (v0.1)

Parallel-order arbitration beyond any-idle-robot, hard node/edge
reservations, deadlock avoidance, WASD teleoperation, battery, persistence.
Traffic avoidance is soft only: busy routes cost infinity in routing (the
stuck-robot case included — an offline robot keeps its route reserved),
a congestion-blocked task fails without retry. The mocking seams in place:
`connect_broker` (one shared MQTT client) and `MqttTransport.publish_program`
(the wire robots answer on).
