#!/usr/bin/env bash
# One-command demo: build images, start dispatcher pod (mosquitto + orchestrator + GUI)
# and spawn the first robot pod. Ubuntu 24.04 + podman, rootless.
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

echo "[1/5] building images..."
podman build -q -t j_okey/ros:jazzy -f deploy/Containerfile.ros .
podman build -q -t j_okey/dispatch:latest -f deploy/Containerfile.dispatch .

echo "[2/5] network..."
podman network exists j_okey || podman network create j_okey >/dev/null

echo "[3/5] dispatcher pod..."
POD="j_okey-dispatch"
podman pod exists "$POD" && podman pod rm -f "$POD" >/dev/null
podman pod create --network j_okey -p 8501:8501 --label j_okey=1 -n "$POD" >/dev/null
podman run -d --pod "$POD" --name mosquitto --label j_okey=1 \
  -v "$(pwd)/deploy/mosquitto.conf:/mosquitto/config/mosquitto.conf:ro" \
  docker.io/eclipse-mosquitto:2 >/dev/null
podman run -d --pod "$POD" --name orchestrator --label j_okey=1 \
  -e MQTT_HOST="$POD" -e MAP_FILE="/app/map/$MAP.json" \
  -e ROBOT_IMAGE=j_okey/ros:jazzy -e NET_NAME=j_okey \
  -v "$SOCKET:/run/podman/podman.sock" \
  j_okey/dispatch:latest python3 /app/orchestrator/main.py >/dev/null
podman run -d --pod "$POD" --name gui --label j_okey=1 \
  -e MQTT_HOST="$POD" \
  -v "$SOCKET:/run/podman/podman.sock" \
  j_okey/dispatch:latest \
  uvicorn gui.server:app --host 0.0.0.0 --port 8501 >/dev/null

echo "[4/5] first robot..."
echo "orchestrator spawns it automatically on a free parking cell (needs the podman socket)"

echo "[5/5] done. GUI: http://localhost:8501"
echo "teardown: deploy/teardown.sh"
