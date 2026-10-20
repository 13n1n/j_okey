# Comment for the assessor (translate/adapt when submitting)

Difficulty: medium. The interesting parts were the fleet-level decisions -
graph reservations vs. naive pathing, deciding what "collision" means with
no physics engine (stop + back-off asymmetry), and cutting VDA5050 down to
the smallest honest subset that still looks like VDA5050 on the wire.

Approach choices worth mentioning:

- Routing is space-time A* over (node, heading, time) with interval
  reservations per node/edge: paths are planned once, forged to the robot
  as a static program of primitives (go forward 1 / turn +-90 / wait S),
  waits are scheduled parts (robots pass each other through the same node
  at different times), the executed tail is released, and per-part
  completion events re-anchor the schedule to reality. Replaced an
  earlier sliding-window claim design that raced at junctions.
- Skipped Gazebo deliberately: every readiness criterion is about routing
  and fleet behavior, so a kinematic ROS 2 node + VDA5050 MQTT spends the
  effort where the assignment scores it.
- Each robot is a real ROS 2 Jazzy container (rclpy, std_msgs/geometry_msgs,
  DDS scoped to the container) with the MQTT client embedded in-process -
  the same split a real AGV fleet would have. The server itself simulates
  nothing: it only sends programs, gathers telemetry and renders each
  robot's last reported pose.
- The orchestrator is plain Python over MQTT (the spec allows it) and talks
  to the host podman socket to spawn/kill robot containers at runtime;
  deployment is a single compose.yaml (mosquitto + web server; robots are
  spawned on demand from the UI).

What I would add next: proper VDA5050 order stitching (base + horizon),
fairness-aware planning priorities, and replayable integration tests
against a scripted broker. The "dark workshop" scenario made fleet
debugging surprisingly fun.

Skipped / not checked: no Gazebo visualization, no battery model, no
multi-host networking, GUI not tested on browsers other than Firefox/Chromium.
