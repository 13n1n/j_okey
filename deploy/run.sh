#!/usr/bin/env bash
# One-command demo: build images, start the dispatcher pod (mosquitto + web
# server). Robots are spawned from the UI ("Add robot") or the API — each is
# a single pod with a single container. Ubuntu 24.04 + podman, rootless.
# Prereq: systemctl --user enable --now podman.socket
set -euo pipefail
cd "$(dirname "$0")/.."
MAP="${MAP:-normal}"

SOCKET="${XDG_RUNTIME_DIR:-/run/user/$(id -u)}/podman/podman.sock"
if [ ! -S "$SOCKET" ]; then
  echo "podman socket not found at $SOCKET"
  echo "run: systemctl --user enable --now podman.socket"
  exit 1
fi

echo "[1/4] building images..."
podman build -q -t j_okey/ros:jazzy -f deploy/Containerfile.ros .
podman build -q -t j_okey/dispatch:latest -f deploy/Containerfile.dispatch .

echo "[2/4] network..."
podman network exists j_okey || podman network create j_okey >/dev/null

echo "[3/4] dispatcher pod (mosquitto + web server)..."
POD="j_okey-dispatch"
podman pod exists "$POD" && podman pod rm -f "$POD" >/dev/null
podman pod create --network j_okey -p 8501:8501 --label j_okey=1 -n "$POD" >/dev/null
podman run -d --pod "$POD" --name mosquitto --label j_okey=1 \
  -v "$(pwd)/deploy/mosquitto.conf:/mosquitto/config/mosquitto.conf:ro" \
  docker.io/eclipse-mosquitto:2 >/dev/null
podman run -d --pod "$POD" --name server --label j_okey=1 \
  -e MQTT_HOST=mosquitto -e SIM_MODE=podman \
  -e ROBOT_MQTT_HOST="$POD" \
  -e ROBOT_IMAGE=j_okey/ros:jazzy -e NET_NAME=j_okey \
  -e PODMAN_URL="unix:///run/podman/podman.sock" \
  -v "$SOCKET:/run/podman/podman.sock" \
  j_okey/dispatch:latest >/dev/null

echo "[4/4] done. UI: http://localhost:8501"
echo "add robots via the UI button or: curl -X POST localhost:8501/api/robots"
echo "teardown: deploy/teardown.sh"
