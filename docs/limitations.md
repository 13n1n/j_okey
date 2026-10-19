# Limitations (intentional MVP cuts)

- **Physics**: kinematic point-ish box; contact = stop, no dynamics, no
  Gazebo. Manual control can leave the guide path (bounded by walls only).
- **Full-path reservations**: a robot locks its entire remaining route
  (TTL 30 s, renewed). Long routes over-block the graph; the standard
  upgrade is a 2-3 node horizon window.
- **Collision avoidance is reactive**: the orchestrator stops robots that
  come within 1 m of each other (one of them idles 10 s to break symmetry).
  Reservations prevent shared nodes/edges, not geometric crossing of
  perpendicular edges beyond node locks.
- **VDA5050 subset**: see docs/vda5050.md - no factsheet, zones, order
  stitching, visualization, real localization.
- **GUI** needs the browser tab focused for WASD keys; canvas is 2D and
  click-only (no pan/zoom). Snapshots push the full robot list at 10 Hz -
  fine for a demo fleet, would need deltas in the hundreds.
- **System tab**: mosquitto has no python telemetry (podman data only);
  process CPU% is a 1 Hz sample and can read 0.0 for bursty-but-idle
  components (e.g. the orchestrator between planning ticks); container
  listing needs the podman socket mounted into the GUI container.
- **No persistence**: mosquitto and orchestrator state is in-memory; a
  restart rebuilds the world and re-spawns one robot.
- **Single map per run**; switching maps = `teardown.sh` + `run.sh` with
  `MAP=` env.
- **Battery** is a constant; charging stations are spawn points only.
- **Security**: anonymous MQTT, no TLS/auth - fine for a localhost demo,
  not for anything else.
