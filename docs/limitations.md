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
- **GUI** autorefreshes at 1 Hz (not 60 fps); keyboard control needs the
  browser tab focused.
- **No persistence**: mosquitto and orchestrator state is in-memory; a
  restart rebuilds the world and re-spawns one robot.
- **Single map per run**; switching maps = `teardown.sh` + `run.sh` with
  `MAP=` env.
- **Battery** is a constant; charging stations are spawn points only.
- **Security**: anonymous MQTT, no TLS/auth - fine for a localhost demo,
  not for anything else.
