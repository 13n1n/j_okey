#!/usr/bin/env bash
# Spawn one robot as its own pod: robot_sim (ROS 2) + vda_bridge (MQTT).
# Env: ROBOT_IMAGE, NET_NAME, PODMAN_URL, MQTT_HOST, INIT_X, INIT_Y
set -euo pipefail
NAME="$1"
MAP="${2:-normal}"
POD="podman"
[ -n "${PODMAN_URL:-}" ] && POD="podman --url $PODMAN_URL"
IMAGE="${ROBOT_IMAGE:-j_okey/ros:jazzy}"
NET="${NET_NAME:-j_okey}"

$POD pod exists "$NAME" && $POD pod rm -f "$NAME" >/dev/null || true
$POD pod create --network "$NET" --label j_okey=1 --name "$NAME" >/dev/null

# robot containers are capped at 1 CPU core / 128 MB (see docs/architecture.md)
$POD run -d --pod "$NAME" --name "$NAME-sim" --label j_okey=1 \
  --cpus=1 --memory=128m \
  -e ROS_LOCALHOST_ONLY=1 -e ROS_DOMAIN_ID=42 \
  "$IMAGE" \
  python3 /app/robot_sim/robot_node.py --ros-args \
    -p robot_name:="$NAME" \
    -p map_file:="/app/map/$MAP.json" \
    -p init_x:="${INIT_X:-1.0}" \
    -p init_y:="${INIT_Y:-1.0}" >/dev/null

$POD run -d --pod "$NAME" --name "$NAME-bridge" --label j_okey=1 \
  --cpus=1 --memory=128m \
  -e ROS_LOCALHOST_ONLY=1 -e ROS_DOMAIN_ID=42 \
  -e ROBOT_NAME="$NAME" -e MQTT_HOST="${MQTT_HOST:-mosquitto}" \
  "$IMAGE" \
  python3 /app/vda_bridge/bridge_node.py >/dev/null

echo "robot $NAME up (map=$MAP at ${INIT_X:-1.0},${INIT_Y:-1.0})"
