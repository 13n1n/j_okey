#!/usr/bin/env python3
"""Order orchestrator / dispatcher (plain Python3 + MQTT, VDA5050 master control).

- dark workshop: keeps every healthy robot moving to random far targets
- node/edge reservations so robots never share a route
- blocks the graph around stuck or offline robots
- collision watch: pairwise proximity -> stop both + cancel orders
- control topic j_okey/control: addRobot / removeRobot / injectFault / clearFault
- spawns/kills robot pods via host podman socket
"""
from __future__ import annotations

import json
import os
import random
import subprocess
import sys
import threading
import time

import paho.mqtt.client as mqtt

sys.path.insert(0, "/app")
from common.graph import WarehouseGraph
from common.names import robot_name
from common.procstats import ProcStatsSampler
from common.vda5050 import msgs
from orchestrator.fleet import Fleet
from orchestrator.planner import Reservations, TokenBucket, far_targets, plan_path

MAP_FILE = os.environ.get("MAP_FILE", "/app/map/normal.json")
MQTT_HOST = os.environ.get("MQTT_HOST", "mosquitto")
ROBOT_IMAGE = os.environ.get("ROBOT_IMAGE", "j_okey/ros:jazzy")
NET_NAME = os.environ.get("NET_NAME", "j_okey")
PODMAN_URL = os.environ.get("PODMAN_URL", "unix:///run/podman/podman.sock")
SPAWN_SCRIPT = os.environ.get("SPAWN_SCRIPT", "/app/spawn_robot.sh")
CONTROL_TOPIC = "j_okey/control"
WORLD_TOPIC = "j_okey/world"
FLEET_TOPIC = "j_okey/fleet"
LOOP_HZ = 1.0
COLLISION_DIST = 1.0


class Orchestrator:
    def __init__(self):
        self.graph = WarehouseGraph.load(MAP_FILE)
        self.map_name = self.graph.name
        self.fleet = Fleet()
        self.res = Reservations()
        self.orders = TokenBucket(2.0)
        self.header = 0
        self.order_seq = 0
        self.lock = threading.Lock()
        self.pod_names: set[str] = set()
        self.mq = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2, client_id="orchestrator")
        self.mq.on_connect = self.on_connect
        self.mq.on_message = self.on_message
        self.mq.connect(MQTT_HOST, 1883, keepalive=30)
        self.mq.loop_start()
        ProcStatsSampler(1.0, self._publish_telemetry).start()
        threading.Thread(target=self.control_loop, daemon=True).start()

    def _publish_telemetry(self, proc: dict) -> None:
        self.mq.publish("j_okey/telemetry/orchestrator", json.dumps(proc), qos=0)

    def _hdr(self) -> int:
        self.header += 1
        return self.header

    # --- MQTT --------------------------------------------------------------
    def on_connect(self, client, userdata, flags, reason_code, *args):
        client.subscribe(msgs.topics_for("+")["state"], qos=0)
        client.subscribe(f"{msgs.INTERFACE}/{msgs.TOPIC_VERSION}/{msgs.MANUFACTURER}/+/connection", qos=1)
        client.subscribe(CONTROL_TOPIC, qos=1)
        client.publish(WORLD_TOPIC, json.dumps({
            "map": self.map_name,
            "bounds": self.graph.bounds,
            "nodes": list(self.graph.nodes.values()),
            "edges": [list(e) for e in self.graph.edges],
        }), qos=1, retain=True)
        client.publish("j_okey/log", "orchestrator online", qos=0)

    def on_message(self, client, userdata, m):
        try:
            data = msgs.decode(m.payload)
        except json.JSONDecodeError:
            return
        if m.topic == CONTROL_TOPIC:
            self.handle_control(client, data)
            return
        serial = data.get("serialNumber", "")
        if not serial or msgs.validate(data):
            return
        now = time.time()
        if m.topic.endswith("/connection"):
            with self.lock:
                entry = self.fleet.entry(serial)
                entry.online = data.get("connectionState") == "ONLINE"
                if entry.online:
                    entry.last_seen = now
                else:
                    entry.last_seen = 0.0
        else:
            with self.lock:
                self.fleet.entry(serial).update_state(data, now)

    def handle_control(self, client, data: dict) -> None:
        ctype = data.get("type")
        if ctype == "addRobot":
            self.spawn_robot()
        elif ctype == "removeRobot":
            self.kill_robot(data.get("name", ""))
        elif ctype in ("injectFault", "clearFault"):
            name = data.get("name", "")
            action = "injectFault" if ctype == "injectFault" else "clearFault"
            client.publish(msgs.topics_for(name)["instantActions"],
                           msgs.encode(msgs.make_instant_actions(name, self._hdr(),
                                                                 [{"actionType": action}])), qos=0)

    # --- robot pods ---------------------------------------------------------
    def free_parking(self) -> dict | None:
        occupied = set()
        with self.lock:
            for r in self.fleet.robots.values():
                occupied.add(r.state.get("lastNodeId", ""))
                occupied.add(r.goal)
        for nid in self.graph.parking_nodes():
            if nid not in occupied:
                return dict(self.graph.nodes[nid])
        return None

    def spawn_robot(self) -> str | None:
        spot = self.free_parking()
        if spot is None:
            return None
        with self.lock:
            name = robot_name(set(self.fleet.robots) | self.pod_names)
            self.pod_names.add(name)
        env = dict(os.environ,
                   PODMAN_URL=PODMAN_URL,
                   ROBOT_IMAGE=ROBOT_IMAGE,
                   NET_NAME=NET_NAME,
                   INIT_X=str(spot["x"]), INIT_Y=str(spot["y"]))
        try:
            subprocess.run([SPAWN_SCRIPT, name, self.map_name], env=env,
                           check=True, timeout=120,
                           stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        except (subprocess.SubprocessError, OSError):
            with self.lock:
                self.pod_names.discard(name)
            return None
        return name

    def kill_robot(self, name: str) -> None:
        if not name or "/" in name or " " in name:
            return
        with self.lock:
            self.pod_names.discard(name)
            self.fleet.forget(name)
            self.res.release_owner(name)
        try:
            subprocess.run(["podman", "--url", PODMAN_URL, "pod", "rm", "-f", name],
                           check=True, timeout=60,
                           stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        except (subprocess.SubprocessError, OSError):
            pass

    # --- business logic -----------------------------------------------------
    def control_loop(self) -> None:
        while True:
            time.sleep(1.0 / LOOP_HZ)
            try:
                with self.lock:
                    self.fleet.sweep(time.time())
                    self.res.sweep(time.time())
                    self.check_stuck()
                    self.check_collisions()
                    self.dark_workshop()
            except Exception as exc:  # one bad robot must not kill dispatching
                print(f"control_loop error: {exc!r}", flush=True)

    def check_stuck(self) -> None:
        for r in self.fleet.robots.values():
            if r.stuck() or not r.online:
                node = r.state.get("lastNodeId", "")
                if node:
                    self.res.acquire(("node", node), f"blocked:{r.serial}", time.time(), ttl=5.0)
                if r.order_id and r.stuck():
                    r.order_id = ""
                    r.goal = ""

    def check_collisions(self) -> None:
        now = time.time()
        entries = [r for r in self.fleet.robots.values() if r.online and r.state]
        for i, a in enumerate(entries):
            for b in entries[i + 1:]:
                pa = a.state.get("mobileRobotPosition", {})
                pb = b.state.get("mobileRobotPosition", {})
                if pa.get("x") is None or pb.get("x") is None:
                    continue
                d = ((pa["x"] - pb["x"]) ** 2 + (pa["y"] - pb["y"]) ** 2) ** 0.5
                if d < COLLISION_DIST:
                    if not (a.in_contact and b.in_contact):
                        for r in (a, b):
                            r.in_contact = True
                            r.order_id = ""
                            r.goal = ""
                            self.send_stop(r.serial)
                        loser = min(a, b, key=lambda r: r.serial)
                        loser.collided_until = now + 10.0  # one backs off assignment-wise
                elif d >= COLLISION_DIST * 1.5:
                    a.in_contact = False
                    b.in_contact = False

    def send_stop(self, serial: str) -> None:
        self.mq.publish(msgs.topics_for(serial)["instantActions"],
                        msgs.encode(msgs.make_instant_actions(
                            serial, self._hdr(), [{"actionType": "stop"}])), qos=0)

    def dark_workshop(self) -> None:
        now = time.time()
        for r in self.fleet.robots.values():
            if not r.online or r.stuck() or r.busy():
                continue
            if r.state.get("operatingMode") != "AUTOMATIC":
                continue
            if r.collided_until > now:
                continue
            if not self.orders.allow(now):
                continue
            start = r.state.get("lastNodeId") or self.graph.nearest_node(
                r.state.get("mobileRobotPosition", {}).get("x", 0.0),
                r.state.get("mobileRobotPosition", {}).get("y", 0.0))
            candidates = [n for n in far_targets(self.graph, start)
                          if self.graph.node_type(n) != "parking"]
            if not candidates:
                continue
            goal = random.choice(candidates)
            path = plan_path(self.graph, start, goal, r.serial, self.res, now)
            if not path or len(path) < 2:
                continue
            self.order_seq += 1
            order_id = f"ord-{self.order_seq}"
            payload = msgs.make_order(
                r.serial, self._hdr(), order_id, 0,
                [{"nodeId": n, "x": self.graph.nodes[n]["x"], "y": self.graph.nodes[n]["y"]}
                 for n in path])
            self.mq.publish(msgs.topics_for(r.serial)["order"], msgs.encode(payload), qos=0)
            r.order_id = order_id
            r.goal = goal
        self.mq.publish(FLEET_TOPIC, json.dumps(self.fleet.summary()), qos=0)


def main() -> None:
    orch = Orchestrator()
    print(f"orchestrator up, map={orch.map_name}", flush=True)
    if os.environ.get("START_ROBOTS", "1") == "1":
        if orch.spawn_robot() is None:
            print("warning: could not spawn initial robot (no free parking?)", flush=True)
    while True:
        time.sleep(3600)


if __name__ == "__main__":
    main()
