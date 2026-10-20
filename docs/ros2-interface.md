# ROS 2 interface (Jazzy)

## Nodes

### robot_sim (`robot_sim/robot_node.py`, one per robot pod)

Parameters: `robot_name`, `map_file`, `init_x`, `init_y`.

| Direction | Topic | Type | Content |
|---|---|---|---|
| pub | `/<name>/pose` | `geometry_msgs/PoseStamped` | 10 Hz, frame `map` |
| pub | `/<name>/status` | `std_msgs/String` | 10 Hz JSON status |
| pub | `/<name>/events` | `std_msgs/String` | one JSON message per completed program part + orderDone/wallStop |
| sub | `/<name>/cmd_order` | `std_msgs/String` | JSON `{"orderId", "orderUpdateId", "points":[{nodeId,x,y}], "program":[{op:go/turn/wait,...}]}` |
| sub | `/<name>/cmd_action` | `std_msgs/String` | JSON `{"action": stop\|pauseOrder\|resumeOrder\|resume\|manualDrive\|injectFault\|clearFault, "direction", "durationMs"}` |
| sub | `/<name>/cmd_vel` | `geometry_msgs/Twist` | direct manual drive, auto-expires after 1 s |

Robot names come from VDA5050 serials and may contain `-`, which is illegal
in ROS topic names - names are sanitized (`sleepy-teapot-42` ->
`/sleepy_teapot_42/...`).

### vda_bridge (`vda_bridge/bridge_node.py`, second container in each pod)

- ROS side: publishes `cmd_order`/`cmd_action`, subscribes `status` and
  `events` (relayed to MQTT immediately, QoS 1).
- MQTT side: VDA5050 order/instantActions -> ROS commands; ROS status ->
  `state` message (10 Hz); connect publishes ONLINE, Last Will publishes
  OFFLINE (retained, QoS 1).

## Why no colcon

Both nodes use only stock message types (`std_msgs`, `geometry_msgs`) and are
launched as plain `python3 <node>.py` with `/opt/ros/jazzy/setup.bash`
sourced by the image entrypoint. That skips ament/colcon packaging for an
MVP; the kinematics and graph logic live in ROS-free modules
(`robot_sim/logic.py`, `common/graph.py`) and are unit-tested without ROS.

## DDS scope

`ROS_LOCALHOST_ONLY=1` and `ROS_DOMAIN_ID=42` in every robot container:
discovery stays inside the pod (sim + bridge share localhost), robots never
see each other's DDS traffic - fleet communication is exclusively MQTT, like
real AGVs behind a vendor gateway.

## Debugging inside a robot pod

```bash
podman exec -it <name>-sim bash
source /opt/ros/jazzy/setup.bash
ros2 topic list
ros2 topic echo /<sanitized_name>/status
ros2 topic pub -1 /<sanitized_name>/cmd_vel geometry_msgs/Twist "{linear: {x: 0.3}}"
```
