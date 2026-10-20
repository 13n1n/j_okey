# Architecture

## Pods (single-level podman, rootless)

```
podman network "j_okey" (bridge, DNS)

+-- pod j_okey-dispatch (published 8501 -> host)
|   +-- mosquitto     MQTT broker (port 1883, anonymous, no persistence)
|   +-- orchestrator  fleet control (python3 + paho-mqtt, host podman socket mounted)
|   +-- gui           FastAPI + WebSockets + Canvas (server.py, static/)
|
+-- pod <robot-name>          (one per robot, spawned at runtime)
|   +-- <name>-sim     ROS 2 node: robot_sim/robot_node.py
|   +-- <name>-bridge  ROS 2 node: vda_bridge/bridge_node.py (rclpy + paho)
+-- pod <another-robot> ...
```

- Robot<->robot and robot<->dispatcher communication is **MQTT (VDA5050-style
  JSON)** through the broker at `j_okey-dispatch` (the dispatcher pod's DNS
  name on the network) - plain TCP via the bridge network, i.e.
  iptables/netavark territory, exactly like a real AGV fleet.
- ROS 2 DDS stays **inside each robot pod** (`ROS_LOCALHOST_ONLY=1`), which is
  the realistic split: robot-internal stack on DDS, fleet-level on MQTT.
- The orchestrator spawns/kills robot pods by talking to the host podman
  socket (`/run/podman/podman.sock` mounted into the orchestrator container).
  The GUI never touches podman; it publishes to the `j_okey/control` topic.

## Data flow

```
                orders (program) / instantActions (MQTT)
 orchestrator ----------------------------------------> every robot bridge
        ^                                                  |
        | state @10Hz, events per part (QoS0/QoS1)         v (ROS topic, pod-local DDS)
        ------------------------------------------------ robot bridge -> robot sim
```

- `state` messages (10 Hz per robot) drive the fleet table, positions on the canvas and
  staleness detection (no state for 3 s -> offline).
- `events` messages (QoS 1) fire right after every completed program part;
  the orchestrator uses them to release the executed tail of a route and
  re-anchor its remaining schedule to actual execution times.
- `connection` Last Will fires `OFFLINE` when a robot pod dies - the
  orchestrator keeps the last node blocked and stops assigning work.
- The GUI server holds the only browser-facing MQTT client: browsers get
  curated JSON snapshots over `/ws` at 40 Hz (world object only when it
  changes) and send control commands back over the same socket, which the
  server maps 1:1 onto MQTT topics. No page reloads, no DOM re-mounts.

## Business logic (orchestrator, 5 Hz loop)

1. expire past intervals from the space-time table, mark stale robots offline
2. stuck robots: drop routes, cancel tasks (their standing claim lapses)
3. collision watch (safety net): pairwise distance < 0.5 m -> pause both,
   staged resume with a back-off loser
4. program supervisor: standing robots renew a rolling 5 s claim on their
   node so nobody plans through them; per-part events re-anchor schedules
   (a drifted robot replans or pauses); idle-mid-program robots are
   detected and their routes dropped
5. routing: **space-time A\*** over (node, heading, time) - one static
   program per robot (go forward 1 / turn +-90 / wait S parts, 1.5 u/s,
   140 deg/s), node/edge intervals never overlap across robots, waits are
   scheduled parts, the executed tail is released as robots advance
6. mission director: fetch/return/deliver phases at stations (0.5-1 s
   handling each), closest idle robot by BFS, oldest-used free recorder
   (skipping recorders with fetches in flight)
7. dark workshop on the archive map: idle couriers wander to random far
   nodes (stations excluded); idle robots park after 5 s elsewhere

## Resource limits

- Every **robot container** (`*-sim`, `*-bridge`) runs capped:
  `--cpus=1 --memory=128m` (set in `deploy/spawn_robot.sh`).
- `orchestrator`, `gui`, `mosquitto` run unlimited - the orchestrator is the
  fleet brain and gets everything the host has.
- All pods/containers carry `--label j_okey=1` so fleet queries
  (`podman ps --filter label=j_okey=1`) never pick up unrelated host
  containers.

## System telemetry (GUI "system" tab)

- Every python component self-reports its **application process** stats at
  1 Hz on `j_okey/telemetry/<container>` (psutil: CPU % of one core, RSS MB,
  uptime) - `common/procstats.py`, wired into robot_sim (via its status JSON,
  forwarded by the bridge), bridge, orchestrator and gui.
- The GUI server also reads the podman socket (mounted read-write next to
  the orchestrator's): `podman ps/pod ls --filter label=j_okey=1` every 3 s
  for container name, pod, state and uptime.
- The system tab joins both sources by container name; mosquitto has no
  python telemetry and shows podman data only.

## Images

- `deploy/Containerfile.ros` - `ros:jazzy-ros-base` + paho-mqtt + project
  code; no colcon build needed (nodes use only stock messages).
- `deploy/Containerfile.dispatch` - `python:3.12-slim` + fastapi/uvicorn/
  paho/podman-cli + orchestrator + gui code.
