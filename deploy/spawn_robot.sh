#!/usr/bin/env bash
# Spawn one robot as ONE pod with ONE container (ROS2 node with the MQTT
# client embedded in-process — no sidecar). Env: ROBOT_IMAGE, NET_NAME,
# PODMAN_URL, MQTT_HOST, INIT_X, INIT_Y
set -euo pipefail
NAME="$1"
MAP="${2:-normal}"
PODMAN="podman"
[ -n "${PODMAN_URL:-}" ] && PODMAN="podman --url $PODMAN_URL"
IMAGE="${ROBOT_IMAGE:-j_okey/ros:jazzy}"
NET="${NET_NAME:-j_okey}"

$PODMAN pod exists "$NAME" && $PODMAN pod rm -f "$NAME" >/dev/null || true
$PODMAN pod create --network "$NET" --label j_okey=1 --name "$NAME" >/dev/null

# robot container capped at 1 CPU core / 128 MB
$PODMAN run -d --pod "$NAME" --name "$NAME-robot" --label j_okey=1 \
  --cpus=1 --memory=128m \
  -e ROS_LOCALHOST_ONLY=1 -e ROS_DOMAIN_ID=42 \
  "$IMAGE" \
  python3 /app/robot_sim/node.py --ros-args \
    -p robot_name:="$NAME" \
    -p map_file:="/app/map/$MAP.json" \
    -p init_x:="${INIT_X:-1.0}" \
    -p init_y:="${INIT_Y:-1.0}" \
    -p mqtt_host:="${MQTT_HOST:-mosquitto}" >/dev/null

echo "robot $NAME up (single container, map=$MAP at ${INIT_X:-1.0},${INIT_Y:-1.0})"
