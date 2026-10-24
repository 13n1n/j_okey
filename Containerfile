# Two images, one file: `dispatch` (web server) and `robot` (ROS2 Jazzy node).
# compose.yaml builds both; robots only need the tagged `robot` image because
# the server starts them itself through the podman socket. The broker target
# (also built by compose) carries iptables for the 'unstable link' demo —
# the server exec's REJECT rules into it (NET_ADMIN, see compose.yaml).

FROM docker.io/library/python:3.14-slim AS dispatch
# uv for reproducible installs from the committed lockfile
COPY --from=ghcr.io/astral-sh/uv:latest /uv /uvx /usr/local/bin/
# podman CLI: the server spawns robot containers through the host socket
RUN apt-get update \
    && apt-get install -y --no-install-recommends podman procps \
    && rm -rf /var/lib/apt/lists/*
WORKDIR /app
COPY pyproject.toml uv.lock ./
RUN uv sync --frozen --no-dev
COPY lib/ /app/lib/
COPY server/ /app/server/
COPY map/ /app/map/
# the tape console prefills its /docs directory from the repo's md tree
COPY *.md /app/
ENV PYTHONUNBUFFERED=1 MQTT_HOST=mosquitto PATH=/app/.venv/bin:$PATH
EXPOSE 8501
CMD ["uvicorn", "server.main:app", "--host", "0.0.0.0", "--port", "8501"]

FROM docker.io/ros:jazzy-ros-base AS robot
COPY --from=ghcr.io/astral-sh/uv:latest /uv /uvx /usr/local/bin/
RUN --mount=type=bind,source=pyproject.toml,target=/tmp/pyproject.toml \
    --mount=type=bind,source=uv.lock,target=/tmp/uv.lock \
    cd /tmp && uv export --frozen --only-group robot --no-hashes -o requirements.txt \
    && uv pip install --system --break-system-packages -r requirements.txt
WORKDIR /app
COPY lib/ /app/lib/
COPY robot_sim/ /app/robot_sim/
COPY map/ /app/map/
ENV ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=42
ENTRYPOINT ["/bin/bash", "-c", "source /opt/ros/jazzy/setup.bash && exec \"$@\"", "--"]
CMD ["python3", "/app/robot_sim/node.py"]

# The MQTT broker with iptables aboard: the 'unstable link' demo (server/
# link_flapper.py) installs REJECT rules in here to flap robot TCP streams.
FROM docker.io/eclipse-mosquitto:2 AS broker
RUN apk add --no-cache iptables
