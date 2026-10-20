"""How POST /api/robots materializes a robot, and how
DELETE /api/robots/{serial} terminates one.

PodmanRobotFactory: one rootless-podman container per robot (the ROS2 node
with the embedded MQTT client), started directly through the podman socket
mounted into the server container; destroy -> podman rm -f.
"""
from __future__ import annotations

import os
import subprocess


class PodmanRobotFactory:
    def __init__(self, dispatcher, map_graph, map_name: str = "normal",
                 mqtt_host: str = "mosquitto"):
        self._dispatcher = dispatcher
        self.map = map_graph
        self.map_name = map_name
        self.mqtt_host = mqtt_host
        self.image = os.environ.get("ROBOT_IMAGE", "j_okey/ros:jazzy")
        self.network = os.environ.get("NET_NAME", "j_okey")
        self.podman_url = os.environ.get("PODMAN_URL")

    def _podman(self) -> list[str]:
        return ["podman", "--url", self.podman_url] if self.podman_url else ["podman"]

    def create(self, serial: str, node_id: str) -> None:
        node = self.map.node(node_id)
        result = subprocess.run(
            self._podman() + [
                "run", "-d", "--name", serial, "--label", "j_okey=1",
                "--network", self.network, "--cpus", "1", "--memory", "128m",
                self.image,
                "python3", "/app/robot_sim/node.py", "--ros-args",
                "-p", f"robot_name:={serial}",
                "-p", f"map_file:=/app/map/{self.map_name}.json",
                "-p", f"init_x:={node.x}",
                "-p", f"init_y:={node.y}",
                "-p", f"mqtt_host:={self.mqtt_host}",
            ],
            capture_output=True, text=True, timeout=120)
        if result.returncode != 0:
            raise RuntimeError(f"podman run failed: {result.stderr.strip()[:500]}")
        self._dispatcher.register(serial, node_id)

    def destroy(self, serial: str) -> None:
        subprocess.run(self._podman() + ["rm", "-f", serial],
                       capture_output=True, timeout=60)
        self._dispatcher.remove_robot(serial)
