# j_okey — warehouse robot dispatcher (FastAPI + VDA5050 + pydantic)

Web application to control a fleet of warehouse robots over VDA5050-style
JSON. Robots are simulated only in their own containers (ROS 2 Jazzy nodes);
the server never simulates anything — it sends programs over MQTT, gathers
telemetry and renders each robot's last reported position on the map.
Prioritized task list; on every incoming robot State (the dispatch tick)
each idle robot takes the first task it can route, so a blocked robot
never starves the queue. Watchdogs requeue tasks whose program was never
echoed and gated robots stuck on the same blocked hop.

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
│                        (occupancy(): any robot's current node —
│                        occupied, idle or not — plus every programmed
│                        robot's remaining route, the driven tail freed
│                        as it advances; edges touching those cost inf;
│                        start == goal = the stay move; PathNotFound
│                        carries the blockers met at the search
│                        frontier — every busy node the reachable
│                        region touches, detours included) +
│                        nearest_edge(x, y, blocked) (closest point on the
│                        closest edge with a free endpoint — the orthogonal
│                        anchor an offroad robot rejoins the graph through)
│                        + cost staticmethods: traffic_cost(busy) and
│                        traffic_cost_away(position, busy) (distance
│                        discount — used for give-way routing) + Task
│                        (comparable: __lt__ = priority desc, FIFO)
├── rpc.py               wire protocol (VDA5050-flavoured, camelCase): Program
│                        of flat parts — rotate/move/wait/grab/drop — State
│                        (with the gated flag), Confirm (dispatcher release
│                        of a node departure) and Control (WASD teleop:
│                        mode switch + move/turn setpoints)
├── world.py             deterministic robot-side physics: fixed dt,
│                        non-holonomic body (forward/backward only, 1.5 m/s,
│                        infinite accel), 160 deg/s pivot, inelastic
│                        infinite-mass border walls (slide, never bounce)
└── agent.py             RobotAgent: Program executor + drive policy,
                          wait/grab/drop are timed dwells, 15 Hz State
                          emission; node departures gated — the robot holds
                          each node it occupies (rotates/waits may still
                          prepare) until the dispatcher confirms it; manual
                          (WASD) mode overrides everything: programs ignored,
                          motion setpoints only, the nearest node passed
                          becomes the occupied one
server/
├── dispatcher.py        the dispatcher, part of the web server:
│                        metaclass=PyMemoizedSafe singleton (lib/singleton.py,
│                        thread-safe memoization keyed on name),
│                        journal of every task (the ready list is derived
│                        from it: priority desc, FIFO within, deps done),
│                        tick = every incoming State: each idle robot takes
│                        the first task it can route (blocked work never
│                        starves the queue),
│                        task dependencies (ref) with state inheritance,
│                        give-way (the nearest idle blocker on a blocked
│                        path gets a direct order to a free adjacent node
│                        away from the requester), stuck/unstuck flag (the
│                        inspector's red button: an operator-flagged jam —
│                        the robot turns into a stuck-like obstacle, idle
│                        robots only), say (a QoS 0 speech bubble published
│                        to one robot), fleet view built
│                        only from incoming States (the fleet itself is the
│                        robots dict on the MapGraph). Confirm handshake:
│                        free next hop -> Confirm; blocked -> flash a
│                        recompiled route (emergency reroute); no
│                        alternative -> the robot holds until traffic clears
│                        (requeued by the stuck watchdog past HOLD_GRACE;
│                        a program never echoed is requeued past
│                        ACCEPT_GRACE).
│                        Offroad robots (> 0.35 m from their node, e.g.
│                        parked somewhere by manual control) rejoin the
│                        graph on their next order: orthogonal blind hop
│                        onto the nearest edge with a free endpoint, then
│                        along that edge to the free endpoint nearest the
│                        landing point — the route search starts there
├── transport.py         connect_broker (the one shared MQTT client:
│                        persistent session, fast reconnect, resubscribes
│                        every open wire on reconnect — a flapped link must
│                        not deafen the dispatcher) + abstract MqttTransport:
│                        a per-robot wire over it (<topic>/state
│                        subscription with its own callback, <topic>/program
│                        + <topic>/confirm + <topic>/control + <topic>/say
│                        (QoS 0) publishing)
├── link_flapper.py      the 'unstable link' demo: while toggled per pod
│                        (stats page checkbox), a daemon thread rejects the
│                        pod's TCP inside the broker container with iptables
│                        (RST) for LINK_FLAP_WINDOW_S of every
│                        LINK_FLAP_PERIOD_S — the pod's MQTT link duty-cycles
│                        dead/alive; QoS 1 + sessions survive, QoS 0 dies
├── robot.py             Robot(MqttTransport, RobotRecord): one dispatcher-side
│                        robot — record + wire mixin, `status` property,
│                        remaining_route(); stuck/unstable operator flags,
│                        a message counter for the UI 'last message' ticker;
│                        registered/unregistered by the Dispatcher
│                        (register/remove_robot)
├── main.py              app factory (static UI) + lifespan: on any closing
│                        signal (SIGINT/SIGTERM -> uvicorn) the spawned pods
│                        are removed before the server exits (graceful exit);
│                        no app.state — the dispatcher singleton realizes
│                        itself lazily
├── api.py               REST routes (thin): module MAP singleton + memoized
│                        dispatcher dependency; POST /api/map = soft reload
│                        (pods swept, dispatchers dropped, MAP rebound)
├── robots_factory.py    PodmanRobotFactory: one labelled container per robot
│                        (capped: 1 CPU, 128 MB RAM), started through the
│                        podman socket; destroy -> rm -f; stats() -> pod
│                        statistics page data; cleanup() -> graceful-exit
│                        label sweep, all removals in parallel with a 3 s
│                        stop grace (containers + emptied pods, running
│                        pods — the server's own — spared)
├── tapes.py             tape inventory for recorder+shelf maps (`archive`):
│                        5 tapes per shelf node (slot 0 = the middle of the
│                        shelf's five concentric circles), 5 files per tape,
│                        a file = path <=128 chars + content <=16384 utf-8
│                        chars; prefilled at startup with /docs (the repo's
│                        *.md tree), /jokes (ithappens.ru stories) and
│                        /discovery (universe facts); fetching a tape into
│                        a recorder is a choreography of ordinary tasks:
│                        swap = grab@recorder -> drop@nearest-free-shelf-
│                        slot (chained with ref), fetch = grab@shelf ->
│                        drop@recorder (waits on the swap grab: the moment
│                        the old tape leaves, any idle robot may already
│                        fetch the new one while another carries the old
│                        tape away); recorders pick by the oldest-unused
│                        rule and reads/writes refresh that clock
├── console.py           the tape console: per-session shell over the tapes
│                        (read/cat, write/tee, append/tea, list/ls/tree;
│                        quoted args, interactive write ending on an empty
│                        line) — line in/sync lines out over REST, fetch
│                        progress and results drained by polling
├── static/index.html    one-shot UI: example.html replica, AJAX 33 ms
│                          (DOM refreshed ~4 Hz), orange route lines, orange
│                          action nodes, robots drawn at their last reported
│                          pose (no interpolation) with speech bubbles (the
│                          QoS 0 say echo), click on a node = spawn
│                          event there (selected robot = direct order to
│                          it), inspector "Take Control" + WASD teleop
│                          (W/S drive, A/D turn 90 deg/s in 5 deg steps),
│                          a live 'last msg +X.XXs' ticker per robot, the
│                          red stuck/unstuck button, a say box (QoS 0),
│                          map dropdown = soft reload + forced window
│                          reload, "stats" page: per-pod table (CPU/RAM free,
│                          uptime green / downtime orange, 'unstable link'
│                          checkbox flapping the pod's TCP via iptables)
│                          replacing the map area; tape console
│                          (recorder+shelf maps only): xterm.js (vendored
│                          in static/vendor) via the console button under
│                          stats or the backquote toggle, shelves drawn 2x
│                          with five concentric circles (contrast ring =
│                          tape present, dark = empty slot), the loaded tape
│                          written on its recorder node
└── data/                 console prefill content: jokes/ (ithappens.ru
                           stories, fetched once at build time) and
                           discovery/ (universe fact files)
robot_sim/
├── runtime.py           ROS-free runtime: shared world+agent + embedded MQTT
│                        (program + confirm + control subscriptions) +
│                        restart checkpoint (pose/rotation/program
│                        progress/gate + manual flag, 15 Hz, container-local
│                        — a restarted container resumes its task or idles
│                        from the last pose)
└── node.py              rclpy shell (params, ~/pose, ~/status topics)
deploy: Containerfile (dispatch | robot | broker build targets), compose.yaml,
mosquitto.conf — all at repo root
```

The dispatcher's fleet view derives **exclusively from incoming State
messages** — robots are `offline` until their first telemetry, and 2 s
without a state counts as `offline` again.

## API

| Method & path | What it does |
|---|---|
| `GET /api/map` | warehouse graph (nodes, edges, bounds) |
| `GET /api/maps` | available map names (map/*.json) |
| `POST /api/map` | `{name}` soft reload: every robot pod swept, every dispatcher (journal, queue, fleet) dropped, MAP rebound; the UI force-reloads the window |
| `GET /api/state` | fleet snapshot: robots, routes, action nodes, queue count, tapes block (shelves' slot occupancy, recorders' loaded tape, tapes in transit — recorder+shelf maps only) |
| `GET /api/stats` | per-pod statistics: cpuFreePct, ramFreePct, uptime (down when not running) |
| `GET /api/queue` | queued tasks in dispatch order |
| `POST /api/tasks` | submit `{node, action?, duration?, priority?, ref?}` — `ref` = predecessor task ids, all `done` before this one routes (failed/cancelled inherited from them) |
| `DELETE /api/queue/{id}` | drop a queued task |
| `GET /api/tasks` | task history |
| `POST /api/events/spawn` | queue a random task (random priority 0–3, ~25% with a dwell action); body `{node?}` targets a specific node (click-to-spawn). The UI `auto` button is pure JS: while on, it refills the queue with spawns whenever queued tasks drop below the robot count (up to `robots ± 1`, randomized) |
| `POST /api/robots` | add robot (spawns a labelled container on a free parking node) |
| `POST /api/robots/{serial}/goto` | direct order `{node}` for that robot — 409 when busy, or blocked with no idle blocker; idle blockers give way (ordered aside) and the order queues until the path frees, waiting for its own robot (never reassigned) |
| `DELETE /api/robots/{serial}` | remove a robot |
| `POST /api/robots/{serial}/orders/cancel` | cancel the robot's active order |
| `POST /api/robots/{serial}/control` | WASD teleoperation: `{manual: true/false}` takes/releases — take is idle-robots-only (409 when busy; a controlled robot is not idle, so a second operator is refused too); while controlled the robot reports `control` status — a stuck-like obstacle traffic routes around, never assigned work or ordered aside; `{move: -1..1}` / `{turn: deg}` are motion setpoints (409 unless under control) |
| `POST /api/robots/{serial}/stuck` | `{stuck: true/false}` — operator-flagged jam (the red inspector button): while stuck the robot reports `stuck`, is never assigned work or ordered aside, traffic routes around its node; sticking is idle-robots-only (409, task kept), unsticking is unconditional |
| `POST /api/robots/{serial}/link` | `{unstable: true/false}` — the network-grace demo: while on, iptables inside the broker rejects the pod's TCP (RST) for `LINK_FLAP_WINDOW_S` (5) of every `LINK_FLAP_PERIOD_S` (10); the pod reconnects through the dead windows (persistent sessions, fast reconnect) — QoS 1 traffic survives, QoS 0 dies |
| `POST /api/robots/{serial}/say` | `{text}` (1-100 chars) — a speech bubble for that robot, published at QoS 0: with the link flapping the message may never arrive; when it does, the robot echoes the bubble back with its telemetry for ~5 s |
| `POST /api/console` | tape console (404 on maps without recorders+shelves): feed `{session, line}` — one input line, returns what it produced synchronously |
| `GET /api/console/{session}` | drain the session's pending output: tape-fetch progress and command results that landed once robots finished |

`wait`/`grab`/`drop` actions all dwell for `duration` seconds at the node
(the action is simulated by a timer on the robot). A task whose goal is the
robot's own node is the stay move: a 1 s wait there. Action nodes are
painted orange in the UI, the whole route is drawn as an orange polyline.
Manual control: the UI sends W/S as `{move: ±1|0}` on keydown/keyup and
A/D as one `{turn: ±5}` every 5/90 s while held — one 90 deg/s stream of
5 deg steps, and even a single tap turns at least 5 deg. A robot parked
off the graph when released rejoins it on its next order (orthogonal hop
onto the nearest free edge, then along that edge to a node).

Network grace (bad-network demo): the stats page carries an `unstable`
checkbox per pod. Toggled on, the server exec's an iptables REJECT (RST)
for that pod's IP inside the broker container — 5 s of dead TCP every
10 s (both env-tunable: `LINK_FLAP_WINDOW_S`/`LINK_FLAP_PERIOD_S`; the
broker image carries iptables and NET_ADMIN for exactly this). MQTT
rides one long-lived TCP stream per pod, so the flap tears the stream;
both paho clients reconnect fast with persistent sessions and
resubscribe (the server re-subscribes every open wire on reconnect — a
clean-session reconnect would silently blind it forever). In-flight
QoS 1 messages are session-buffered and redelivered (at-least-once, so
duplicates are possible — the wire protocol already tolerates them:
Program application is reset+set, Confirm is stale-node-ignored, State
is last-wins); a QoS 0 `say` sent into a dead window is simply gone.
The inspector's `last msg +X.XXs` ticker climbs through the dead
windows and snaps back on the next state that gets through.

Tape console (recorder+shelf maps, currently `archive`; this very README
rides on tape as `/docs/README.md`): the console button under stats — or
the backquote key, toggling between the console and the previous view —
opens an xterm.js terminal with `read`/`cat`, `write`/`tee`,
`append`/`tea` and `list`/`ls`/`tree`; quoted arguments count as one
argument, `write <path>` without content enters interactive mode (every
line becomes file content, an empty line finalizes, Ctrl+C cancels).
Files live on magnetic tapes: five per shelf node (the shelf's five
concentric circles — contrast ring = tape present), five files per tape,
path <=128 chars, content <=16384 utf-8 chars, and a tape must sit in a
recorder before anything is read from or written to it. The store picks
the oldest-unused recorder, and when that one is loaded the old tape is
swapped out first — the swap is split (grab, then a separately acked drop
at the nearest free shelf slot) so the moment the old tape leaves the
recorder any idle robot can already fetch the new tape while another
carries the old one away. Reading or writing refreshes the recorder's
last-use clock. `/docs` mirrors the repo's *.md tree at startup,
`/jokes` holds fetched ithappens.ru stories, `/discovery` universe facts
— spread over the tapes at random.
