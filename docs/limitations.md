# Limitations (intentional MVP cuts)

- **Physics**: kinematic point-ish box; contact = stop, no dynamics, no
  Gazebo. Manual control can leave the guide path (bounded by walls only).
  Program timing is exact (no acceleration), so schedule drift is only
  link latency + pauses - re-anchored from per-part events.
- **Space-time planning is priority-based** (first come, first served):
  a robot planning later waits or detours. No fairness guarantee under
  extreme congestion; horizon (45 s) caps waits, past it the request
  fails and is retried by the caller.
- **Collision avoidance is planned, with a reactive safety net**: the
  interval table guarantees conflict-free programs (>= one hop of
  separation at junctions by construction); the proximity watch (0.5 m)
  pauses both robots if physics drift ever beats the schedule.
- **VDA5050 subset**: see docs/vda5050.md - no factsheet, zones, order
  stitching, visualization, real localization.
- **GUI** needs the browser tab focused for WASD keys; canvas is 2D and
  click-only (no pan/zoom). Snapshots push the full robot list at 40 Hz -
  fine for a demo fleet, would need deltas in the hundreds.
- **Tape archive**: one op at a time per terminal is not enforced (two
  terminals can race for the same tape; the mount guard serializes swaps
  but interleavings may surface "no such file" mid-race). Tapes are
  returned to their home shelf or the first shelf with a free slot.
  Prefilled files are random slices of the built-in docs, not real content.
- **Queue mode**: ops require a robot delivery even when trivial; with zero
  robots online the queue grows unboundedly and consoles sleep forever.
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
