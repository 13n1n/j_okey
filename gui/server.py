"""GUI server: FastAPI + WebSocket bridge between the browser and MQTT.

- GET /          static single-page app (gui/static)
- WS  /ws        pushes {world?, fleet, robots, connections} at 10 Hz;
                 receives control commands (see gui/state.apply_command)

One server-side MQTT client for all browsers; the page never talks MQTT.
"""
from __future__ import annotations

import asyncio
import json
import os
import subprocess
import sys
import threading
import time

import paho.mqtt.client as mqtt
from fastapi import FastAPI, WebSocket, WebSocketDisconnect
from fastapi.responses import FileResponse
from fastapi.staticfiles import StaticFiles

sys.path.insert(0, "/app")
from common.procstats import ProcStatsSampler
from common.vda5050 import msgs
from gui import state

PUSH_HZ = 10.0
CONTROL_TOPIC = "j_okey/control"
WORLD_TOPIC = "j_okey/world"
FLEET_TOPIC = "j_okey/fleet"
TELEMETRY_TOPIC = "j_okey/telemetry/+"
PODMAN_URL = os.environ.get("PODMAN_URL", "unix:///run/podman/podman.sock")


class Hub:
    def __init__(self):
        self.lock = threading.Lock()
        self.world: dict = {}
        self.fleet: list[dict] = []
        self.states: dict[str, dict] = {}
        self.connections: dict[str, str] = {}
        self.telemetry: dict[str, dict] = {}
        self.podman_containers: list[dict] = []
        self.podman_pods: list[dict] = []
        self.mq = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2, client_id="gui-server")
        self.mq.on_connect = self._on_connect
        self.mq.on_message = self._on_message
        host = os.environ.get("MQTT_HOST", "j_okey-dispatch")
        self.mq.connect(host, 1883, keepalive=30)
        self.mq.loop_start()
        ProcStatsSampler(1.0, self._publish_own_telemetry).start()
        threading.Thread(target=self._poll_podman_loop, daemon=True).start()

    def _publish_own_telemetry(self, proc: dict) -> None:
        self.mq.publish("j_okey/telemetry/gui", json.dumps(proc), qos=0)

    def _poll_podman_loop(self) -> None:
        while True:
            pods = self._podman_ps(["pod", "ls", "--filter", "label=j_okey=1", "--format", "json"])
            containers = state.normalize_containers(self._podman_ps(
                ["ps", "-a", "--filter", "label=j_okey=1", "--format", "json"]))
            names = state.pod_name_map(pods)
            for c in containers:
                c["pod"] = names.get(c["pod"], c["pod"])
            with self.lock:
                self.podman_containers = containers
                self.podman_pods = [{"name": p.get("Name", ""), "status": p.get("Status", "")}
                                    for p in pods if isinstance(p, dict)]
            time.sleep(3.0)

    @staticmethod
    def _podman_ps(args: list[str]) -> list[dict]:
        try:
            out = subprocess.run(
                ["podman", "--url", PODMAN_URL] + args,
                capture_output=True, timeout=15)
            data = json.loads(out.stdout or "[]")
            return data if isinstance(data, list) else []
        except (subprocess.SubprocessError, json.JSONDecodeError, OSError):
            return []

    def _on_connect(self, client, userdata, flags, reason_code, *args):
        client.subscribe(WORLD_TOPIC, qos=1)
        client.subscribe(FLEET_TOPIC, qos=0)
        client.subscribe(msgs.topics_for("+")["state"], qos=0)
        client.subscribe(f"{msgs.INTERFACE}/{msgs.TOPIC_VERSION}/{msgs.MANUFACTURER}/+/connection", qos=1)
        client.subscribe(TELEMETRY_TOPIC, qos=0)

    def _on_message(self, client, userdata, m):
        try:
            data = json.loads(m.payload)
        except json.JSONDecodeError:
            return
        with self.lock:
            if m.topic == WORLD_TOPIC:
                self.world = data
            elif m.topic == FLEET_TOPIC:
                self.fleet = data
            elif m.topic.startswith("j_okey/telemetry/"):
                self.telemetry[m.topic.rsplit("/", 1)[1]] = data
            elif m.topic.endswith("/connection"):
                self.connections[data.get("serialNumber", "")] = data.get("connectionState", "")
            elif m.topic.endswith("/state"):
                sn = data.get("serialNumber", "")
                if sn:
                    self.states[sn] = data

    def snapshot(self, include_world: bool) -> dict:
        with self.lock:
            world = self.world if include_world else None
            fleet = list(self.fleet)
            robots = [state.robot_view(s) for s in self.states.values()]
            connections = dict(self.connections)
            telemetry = dict(self.telemetry)
            containers = list(self.podman_containers)
            pods = [p["name"] for p in self.podman_pods]
        return state.snapshot(world, fleet, robots, connections) | {
            "system": {
                "containers": state.system_rows(containers, telemetry, time.time()),
                "pods": pods,
            },
        }

    def world_json(self) -> str:
        with self.lock:
            return json.dumps(self.world, sort_keys=True)

    def handle_command(self, cmd: dict) -> None:
        mapped = state.apply_command(cmd)
        if mapped is None:
            return
        kind, payload = mapped
        if kind == "control":
            self.mq.publish(CONTROL_TOPIC, json.dumps(payload), qos=1)
        else:
            self.mq.publish(msgs.topics_for(cmd["name"])["instantActions"],
                            json.dumps(payload), qos=0)


hub = Hub()
app = FastAPI()
app.mount("/static", StaticFiles(directory=os.path.join(os.path.dirname(__file__), "static")), name="static")


@app.get("/")
async def index():
    return FileResponse(os.path.join(os.path.dirname(__file__), "static", "index.html"))


async def _receiver(ws: WebSocket) -> None:
    while True:
        cmd = await ws.receive_json()
        try:
            hub.handle_command(cmd)
        except Exception:
            pass


@app.websocket("/ws")
async def ws_endpoint(ws: WebSocket):
    await ws.accept()
    rx = asyncio.create_task(_receiver(ws))
    last_world = None
    try:
        while True:
            world_changed = hub.world_json() != last_world
            snap = hub.snapshot(include_world=world_changed)
            if world_changed:
                last_world = hub.world_json()
            await ws.send_json(snap)
            await asyncio.sleep(1.0 / PUSH_HZ)
    except WebSocketDisconnect:
        pass
    finally:
        rx.cancel()
