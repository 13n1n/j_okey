# Running

## Prerequisites (Ubuntu 24.04)

- `podman` (>= 4.x, present in the distro repo)
- rootless podman socket for runtime robot spawning:

```bash
systemctl --user enable --now podman.socket
# verify
ls $XDG_RUNTIME_DIR/podman/podman.sock
```

- ~2 GB free for images (`ros:jazzy-ros-base` is the big one, first pull
  takes a few minutes).

## Start

```bash
./deploy/run.sh                 # normal map
MAP=hardcore ./deploy/run.sh    # stress-test map
```

What it does: builds both images, creates the `j_okey` network and the
dispatcher pod (mosquitto + orchestrator + GUI on
[localhost:8501](http://localhost:8501)), then spawns the first robot on a
free parking cell.

## Using the GUI

- **Fleet view** (nothing selected): status table - idle / with task /
  active / manual / stuck / offline - plus *Add robot* (random funny name,
  spawns a new pod on a free parking cell; unbounded while parking lasts).
  Click a table row or a robot on the map to select it.
- **Inspector** (robot selected):
  - `W`/`S`/`A`/`D` keys (hold to drive continuously, 0.5 s quantum per
    press at 0.6 m/s / 45 deg/s) or the on-screen pad - the robot switches
    to MANUAL and stops taking orders.
  - *Resume auto* - back to AUTOMATIC; if the robot was driven off the guide
    path it returns to the nearest edge over an orthogonal L-path first.
  - *Stop*, *Simulate stuck* / *Clear fault* - fault injection for testing
    the orchestrator (stuck robots get their node blocked fleet-wide).
  - *Remove robot* - kills the pod and wipes its task (confirm dialog).

The page updates seamlessly: the server pushes JSON snapshots over a
WebSocket at 10 Hz and the map is redrawn on a canvas each frame. The map
has coordinate axes along the left and bottom walls (meters); robots are
drawn as an eyeball whose pupil points where the robot is heading.

**System tab** (top-left): live table of all j_okey containers - pod, state
and uptime from podman, CPU % (of one core, mini bar) and RSS MB from each
application process via MQTT telemetry, plus the resource limit each
container was started with (robot pods: 1 CPU / 128 MB; orchestrator and
services: unlimited).

## Stop / clean

```bash
./deploy/teardown.sh            # removes all j_okey pods
podman network rm j_okey        # optional
```

## Tests

```bash
python3 -m pytest               # anywhere on the host, no ROS required
```

44 tests: map graph (BFS, articulation points, projections), planner
(reservations, rate limiter), VDA5050 codec round-trips, robot kinematics
state machine, fleet staleness logic, GUI command mapping, name generator.

## Troubleshooting

| Symptom | Fix |
|---|---|
| `podman socket not found` | `systemctl --user enable --now podman.socket`, re-login if needed |
| GUI empty / "waiting for orchestrator world" | `podman logs orchestrator`, `podman logs mosquitto`, `podman logs gui` |
| Robot added but never appears | `podman ps -a | grep sim`, then `podman logs <name>-sim` and `podman logs <name>-bridge` |
| Port 8501 busy | edit the publish in `deploy/run.sh` |
| Watch the wire | `podman exec mosquitto mosquitto_sub -t 'uagv/#' -v` |
