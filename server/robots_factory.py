"""Robot factories: how POST /api/robots materializes a robot.

LocalRobotFactory -> in-process simulated agent (MemoryTransport).
PodmanRobotFactory -> one podman pod, one container (ROS2 node with the
embedded MQTT client), via deploy/spawn_robot.sh.
"""
from __future__ import annotations

import os
import subprocess
from abc import ABC, abstractmethod


class RobotFactory(ABC):
    @abstractmethod
    def create(self, serial: str, node_id: str) -> None: ...


def _resolve_script(script: str | None) -> str:
    """Container layout keeps it at /app/spawn_robot.sh; repo runs use the
    relative deploy/ path. First existing candidate wins."""
    candidates = [script, os.environ.get("SPAWN_SCRIPT"),
                  "/app/spawn_robot.sh", "deploy/spawn_robot.sh"]
    for c in candidates:
        if c and os.path.exists(c):
            return c
    raise RuntimeError(
        f"spawn_robot.sh not found (looked in {[c for c in candidates if c]})")


class LocalRobotFactory(RobotFactory):
    def __init__(self, dispatcher) -> None:  # server.dispatcher.Dispatcher
        self._dispatcher = dispatcher

    def create(self, serial: str, node_id: str) -> None:
        self._dispatcher.spawn_local_robot(serial, node_id)


class PodmanRobotFactory(RobotFactory):
    def __init__(self, map_graph, map_name: str = "normal", mqtt_host: str = "mosquitto",
                 script: str | None = None):
        self.map = map_graph
        self.map_name = map_name
        self.mqtt_host = mqtt_host
        self.script = _resolve_script(script)

    def create(self, serial: str, node_id: str) -> None:
        node = self.map.node(node_id)
        # robots live in their own pods: the broker is reachable there under
        # the dispatcher POD name (network DNS), not the in-pod container name
        host = os.environ.get("ROBOT_MQTT_HOST", self.mqtt_host)
        env = dict(os.environ, MQTT_HOST=host,
                   INIT_X=str(node.x), INIT_Y=str(node.y))
        result = subprocess.run(["bash", self.script, serial, self.map_name],
                                env=env, capture_output=True, text=True, timeout=120)
        if result.returncode != 0:
            raise RuntimeError(f"spawn_robot.sh failed: {result.stderr.strip()[:500]}")
