# Architecture

## Pods (single-level podman, rootless)

```
podman network "j_okey" (bridge, DNS)

+-- pod j_okey-dispatch (published 8501 -> host)
|   +-- mosquitto     MQTT broker (port 1883, anonymous, no persistence)
|   +-- orchestrator  fleet control (python3 + paho-mqtt, host podman socket mounted)
|   +-- gui           streamlit + plotly (MQTT client)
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
                orders / instantActions (MQTT, QoS0)
 orchestrator ----------------------------------------> every robot bridge
       ^                                                  |
       | state @2Hz, connection w/ LWT (QoS0/QoS1)        v (ROS topic, pod-local DDS)
       ------------------------------------------------ robot bridge -> robot sim
```

- `state` messages drive the fleet table, positions on the canvas and
  staleness detection (no state for 3 s -> offline).
- `connection` Last Will fires `OFFLINE` when a robot pod dies - the
  orchestrator keeps the last node blocked and stops assigning work.
- GUI subscribes to everything read-only and publishes instant actions for
  manual control.

## Business logic (orchestrator, 1 Hz loop)

1. sweep expired reservations, mark stale robots offline
2. stuck robots: block their last node for everyone, cancel their task
3. collision watch: pairwise distance < 1 m -> stop both, loser idles 10 s
4. dark workshop: every idle AUTOMATIC robot gets an order to a random far
   node (hop distance >= 50% of eccentricity, articulation points excluded,
   parking spots excluded), path locked via node/edge reservations

## Images

- `deploy/Containerfile.ros` - `ros:jazzy-ros-base` + paho-mqtt + project
  code; no colcon build needed (nodes use only stock messages).
- `deploy/Containerfile.dispatch` - `python:3.12-slim` + streamlit/plotly/
  paho/podman-cli + orchestrator + gui code.
