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
- **Inspector** (robot selected):
  - `W`/`S`/`A`/`D` keys (or buttons) - manual drive, 0.5 s per keypress at
    0.6 m/s / 45 deg/s; the robot switches to MANUAL and stops taking orders.
  - *Resume auto* - back to AUTOMATIC; if the robot was driven off the guide
    path it returns to the nearest edge over an orthogonal L-path first.
  - *Stop*, *Simulate stuck* / *Clear fault* - fault injection for testing
    the orchestrator (stuck robots get their node blocked fleet-wide).
  - *Remove robot* - kills the pod and wipes its task (confirm dialog).

## Stop / clean

```bash
./deploy/teardown.sh            # removes all j_okey pods
podman network rm j_okey        # optional
```

## Tests

```bash
python3 -m pytest               # anywhere on the host, no ROS required
```

32 tests: map graph (BFS, articulation points, projections), planner
(reservations, rate limiter), VDA5050 codec round-trips, robot kinematics
state machine, fleet staleness logic, name generator.

## Troubleshooting

| Symptom | Fix |
|---|---|
| `podman socket not found` | `systemctl --user enable --now podman.socket`, re-login if needed |
| GUI empty / "Waiting for orchestrator" | `podman logs orchestrator`, `podman logs mosquitto` |
| Robot added but never appears | `podman ps -a | grep sim`, then `podman logs <name>-sim` and `podman logs <name>-bridge` |
| Port 8501 busy | edit the publish in `deploy/run.sh` |
| Watch the wire | `podman exec mosquitto mosquitto_sub -t 'uagv/#' -v` |
