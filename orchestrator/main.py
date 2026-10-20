#!/usr/bin/env python3
"""Order orchestrator / dispatcher (plain Python3 + MQTT, VDA5050 master control).

- dark workshop: keeps every healthy robot moving to random far targets
- node/edge reservations so robots never share a route
- blocks the graph around stuck or offline robots
- collision watch: pairwise proximity -> stop both + cancel orders
- tape archive: console ops -> fetch/return/deliver missions (see storage.py)
- idle > 5 s with no work -> order to a free parking cell
- control topic j_okey/control: addRobot / removeRobot / injectFault /
  clearFault / changeMap / spawnEvent / toggleEvents
- spawns/kills robot pods via host podman socket
"""
from __future__ import annotations

import faulthandler
import glob
import json
import os
import random
import signal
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
from orchestrator.director import Director
from orchestrator.fleet import Fleet
from orchestrator.planner import (DROP_AFTER, REPLAN_AFTER, Reservations,
                                  TokenBucket, claim_window, corridor_contested,
                                  far_targets, release_behind, reroute)
from orchestrator.storage import Storage

MAP_FILE = os.environ.get("MAP_FILE", "/app/map/normal.json")
MAPS_DIR = os.environ.get("MAPS_DIR", "/app/map")
MQTT_HOST = os.environ.get("MQTT_HOST", "mosquitto")
ROBOT_IMAGE = os.environ.get("ROBOT_IMAGE", "j_okey/ros:jazzy")
NET_NAME = os.environ.get("NET_NAME", "j_okey")
PODMAN_URL = os.environ.get("PODMAN_URL", "unix:///run/podman/podman.sock")
SPAWN_SCRIPT = os.environ.get("SPAWN_SCRIPT", "/app/spawn_robot.sh")
CONTROL_TOPIC = "j_okey/control"
WORLD_TOPIC = "j_okey/world"
FLEET_TOPIC = "j_okey/fleet"
SYSTEM_TOPIC = "j_okey/system"
CONSOLE_IN = "j_okey/console/in"
CONSOLE_OUT = "j_okey/console/out"
LOOP_HZ = 5.0
COLLISION_DIST = 1.0
IDLE_PARK_AFTER = 5.0


class Orchestrator:
    def __init__(self):
        self.graph = WarehouseGraph.load(MAP_FILE)
        self.map_name = self.graph.name
        self.maps = sorted(os.path.splitext(os.path.basename(p))[0]
                           for p in glob.glob(os.path.join(MAPS_DIR, "*.json")))
        self.storage = Storage(self.graph)
        self.director = Director(self.storage, self.graph, self._console)
        self.fleet = Fleet()
        self.res = Reservations()
        self.orders = TokenBucket(6.0)
        self.header = 0
        self.order_seq = 0
        self.lock = threading.RLock()  # reentrant: loop holds it across helpers
        self.pod_names: set[str] = set()
        self.events_paused = bool(self.storage.storage_mode)  # auto-play on queue maps
        self.next_event_at = 0.0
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
        client.subscribe(CONSOLE_IN, qos=1)
        self.publish_world()
        client.publish("j_okey/log", "orchestrator online", qos=0)

    def publish_world(self) -> None:
        self.mq.publish(WORLD_TOPIC, json.dumps({
            "map": self.map_name,
            "bounds": self.graph.bounds,
            "nodes": list(self.graph.nodes.values()),
            "edges": [list(e) for e in self.graph.edges],
        }), qos=1, retain=True)

    def _console(self, term: str, lines: list, state: str = "idle") -> None:
        if term:
            self.mq.publish(CONSOLE_OUT, json.dumps(
                {"term": term, "lines": lines, "state": state}), qos=0)

    def on_message(self, client, userdata, m):
        try:
            data = msgs.decode(m.payload)
        except json.JSONDecodeError:
            return
        if m.topic == CONTROL_TOPIC:
            self.handle_control(client, data)
            return
        if m.topic == CONSOLE_IN:
            with self.lock:
                self.director.submit(str(data.get("term", "")), str(data.get("cmd", "")))
            return
        serial = data.get("serialNumber", "")
        if not serial or msgs.validate(data):
            return
        now = time.time()
        # ghost gate: dying pods keep publishing for a few seconds after
        # change_map/kill; ignore serials nobody spawned or tracks anymore
        with self.lock:
            if serial not in self.pod_names and serial not in self.fleet.robots:
                return
        if m.topic.endswith("/connection"):
            with self.lock:
                entry = self.fleet.entry(serial)
                entry.online = data.get("connectionState") == "ONLINE"
                if entry.online:
                    entry.last_seen = now
                    entry.offline_blocked = False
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
        elif ctype == "changeMap":
            self.change_map(str(data.get("map", "")))
        elif ctype == "spawnEvent":
            self.spawn_event()
        elif ctype == "toggleEvents":
            with self.lock:
                self.events_paused = not self.events_paused
        elif ctype in ("injectFault", "clearFault"):
            name = data.get("name", "")
            action = "injectFault" if ctype == "injectFault" else "clearFault"
            client.publish(msgs.topics_for(name)["instantActions"],
                           msgs.encode(msgs.make_instant_actions(name, self._hdr(),
                                                                 [{"actionType": action}])), qos=0)

    # --- map switching -------------------------------------------------------
    def change_map(self, name: str) -> None:
        if name not in self.maps or name == self.map_name:
            return
        with self.lock:
            doomed = list(self.fleet.robots) + sorted(self.pod_names)
            self.map_name = name
            self.graph = WarehouseGraph.load(os.path.join(MAPS_DIR, f"{name}.json"))
            self.storage = Storage(self.graph)
            self.director = Director(self.storage, self.graph, self._console)
            self.fleet = Fleet()
            self.res = Reservations()
            self.pod_names = set()
            self.events_paused = bool(self.storage.storage_mode)
            self.next_event_at = time.time() + 3.0
            self.publish_world()
        for pod in doomed:
            try:
                subprocess.run(["podman", "--url", PODMAN_URL, "pod", "rm", "-f", pod],
                               check=True, timeout=60,
                               stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
            except (subprocess.SubprocessError, OSError):
                pass
        with self.lock:  # drop any entries recreated by late messages
            for pod in doomed:
                self.fleet.forget(pod)
        print(f"map switched to {name}, spawning fresh robot", flush=True)
        self.spawn_robot()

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
                   INIT_X=f"{float(spot['x']):.3f}", INIT_Y=f"{float(spot['y']):.3f}")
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
        pub_at = 0.0
        while True:
            time.sleep(1.0 / LOOP_HZ)
            now = time.time()
            try:
                with self.lock:
                    self.fleet.sweep(now)
                    self.res.sweep(now)
                    self.check_stuck()
                    self.check_collisions()
                    self.standing_claims(now)
                    self.tick_routes(now)
                    self.director.tick(self.fleet, self.start_route, now)
                    self.dark_workshop()
                    self.park_idle(now)
                    self.tick_events(now)
                    if now - pub_at > 1.0:
                        self.publish_system()
                        pub_at = now
            except Exception as exc:  # one bad robot must not kill dispatching
                print(f"control_loop error: {exc!r}", flush=True)

    # --- unified route follower (claims, junction passing) ------------------
    def standing_claims(self, now: float) -> None:
        """A robot occupies its node: renewed short claim so nobody routes
        through a standing (driving or waiting) robot."""
        for r in self.fleet.robots.values():
            node = r.state.get("lastNodeId", "")
            if r.online and node in self.graph.nodes:
                self.res.acquire(("node", node), r.serial, now, ttl=5.0)

    def start_route(self, serial: str, target: str, purpose: str,
                    meta: dict | None = None) -> bool:
        """Plan serial->target and hand the robot to the route follower."""
        r = self.fleet.robots.get(serial)
        if r is None or target not in self.graph.nodes:
            return False
        start = r.state.get("lastNodeId", "")
        if start not in self.graph.nodes:
            return False
        route = self.graph.bfs_path(start, target)
        if not route:
            return False
        r.route = route
        r.route_purpose = purpose
        r.route_meta = meta or {}
        r.wait_since = None
        r.parked = False
        return True

    def drop_route(self, r, notify_director: bool = True) -> None:
        if r.route_purpose == "mission" and notify_director:
            self.director.on_route_lost(r)
        r.route = None
        r.route_purpose = ""
        r.route_meta = {}
        r.wait_since = None
        self.res.release_owner(r.serial)
        self.standing_claims(time.time())

    def tick_routes(self, now: float) -> None:
        for r in list(self.fleet.robots.values()):
            manual = r.state.get("operatingMode") == "MANUAL"
            if (not r.online or r.stuck() or manual) and r.route:
                self.drop_route(r)
                continue
            if r.in_contact:
                continue  # collision cooldown: don't re-drive into each other
            route = r.route
            if not route:
                continue
            node = r.state.get("lastNodeId", "")
            if node not in route:
                self.drop_route(r)
                continue
            pos = route.index(node)
            if pos == len(route) - 1:  # arrived
                release_behind(self.res, route, pos, r.serial)
                purpose, meta = r.route_purpose, r.route_meta
                r.route = None
                r.route_purpose = ""
                r.route_meta = {}
                r.wait_since = None
                if purpose == "park":
                    r.parked = True
                elif purpose == "mission":
                    self.director.on_arrive(r, meta)
                continue
            release_behind(self.res, route, pos, r.serial)
            if r.busy():
                continue  # still executing the current window order
            if corridor_contested(self.res, self.graph, route, pos, r.serial, now):
                alt = reroute(self.res, self.graph, route, pos, r.serial, now)
                if alt and len(alt) > 1:
                    r.route = alt
                    route = alt
                    pos = 0
                    r.wait_since = None
            if self.claim_and_go(r, route, pos, now):
                r.wait_since = None
                continue
            if r.wait_since is None:
                r.wait_since = now
            elif now - r.wait_since > REPLAN_AFTER:
                alt = reroute(self.res, self.graph, route, pos, r.serial, now)
                if alt and alt != route:
                    r.route = alt
                    r.wait_since = None
                elif now - r.wait_since > DROP_AFTER:
                    self.drop_route(r)

    def claim_and_go(self, r, route: list[str], pos: int, now: float) -> bool:
        legs = claim_window(self.res, route, pos, r.serial, now)
        if legs <= 0:
            return False
        self.order_seq += 1
        payload = msgs.make_order(
            r.serial, self._hdr(), f"rt-{self.order_seq}", 0,
            [{"nodeId": n, "x": self.graph.nodes[n]["x"], "y": self.graph.nodes[n]["y"]}
             for n in route[pos:pos + legs + 1]])
        self.mq.publish(msgs.topics_for(r.serial)["order"], msgs.encode(payload), qos=0)
        return True

    def park_idle(self, now: float) -> None:
        for r in self.fleet.robots.values():
            if r.route or r.mission or not r.online or r.stuck():
                r.idle_since = None
                continue
            if r.busy():
                r.idle_since = None
                r.parked = False
                continue
            if r.idle_since is None:
                r.idle_since = now
                continue
            if r.parked or now - r.idle_since < IDLE_PARK_AFTER:
                continue
            if r.state.get("operatingMode") != "AUTOMATIC":
                continue
            spot = self.free_parking()
            if spot is None:
                continue
            if self.start_route(r.serial, spot["id"], "park"):
                r.goal = spot["id"]

    def tick_events(self, now: float) -> None:
        if self.storage.storage_mode or self.events_paused or now < self.next_event_at:
            return
        n = max(1, len(self.fleet.robots))
        self.next_event_at = now + max(2.0, 8.0 / n)
        self.spawn_event()

    def spawn_event(self) -> None:
        op, path, text = self.director.random_op()
        self.director.submit("", f'{op} "{text}" {path}' if op == "write" else f"{op} {path}")

    def publish_system(self) -> None:
        self.mq.publish(SYSTEM_TOPIC, json.dumps({
            "map": self.map_name,
            "maps": self.maps,
            "queue": self.director.queue_len,
            "events_paused": self.events_paused,
            "missions": [{"id": m.id, "kind": m.kind, "phase": m.phase,
                          "robot": m.robot, "target": m.target(self.storage),
                          "handling": m.handling_until is not None,
                          "done": m.done}
                         for m in self.director.missions if not m.done],
            **self.storage.info(),
        }), qos=0)

    def check_stuck(self) -> None:
        now = time.time()
        for r in self.fleet.robots.values():
            node = r.state.get("lastNodeId", "")
            if r.stuck() or not r.online:
                if r.route:
                    self.drop_route(r, notify_director=r.stuck())
                if r.order_id:
                    r.order_id = ""
                    r.goal = ""
                if r.stuck() and node:
                    # standing claims lapse with the robot's own 5 s renewal;
                    # stuck robots keep renewing while their state flows
                    pass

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
        if self.storage.storage_mode:  # wander only where tapes need couriers
            for r in self.fleet.robots.values():
                if not r.online or r.stuck() or r.route or r.mission:
                    continue
                if r.state.get("operatingMode") != "AUTOMATIC":
                    continue
                if r.collided_until > now or r.busy():
                    continue
                if not self.orders.allow(now):
                    continue
                start = r.state.get("lastNodeId") or self.graph.nearest_node(
                    r.state.get("mobileRobotPosition", {}).get("x", 0.0),
                    r.state.get("mobileRobotPosition", {}).get("y", 0.0))
                candidates = [n for n in far_targets(self.graph, start)
                              if self.graph.node_type(n) not in ("parking", "shelf", "recorder")]
                if not candidates:
                    continue
                goal = random.choice(candidates)
                if self.start_route(r.serial, goal, "wander"):
                    r.goal = goal
        # queue maps: events drive the motion, idle robots park after 5 s
        self.mq.publish(FLEET_TOPIC, json.dumps(self.fleet.summary()), qos=0)


def main() -> None:
    faulthandler.register(signal.SIGUSR1)
    orch = Orchestrator()
    print(f"orchestrator up, map={orch.map_name}", flush=True)
    if os.environ.get("START_ROBOTS", "1") == "1":
        if orch.spawn_robot() is None:
            print("warning: could not spawn initial robot (no free parking?)", flush=True)
    while True:
        time.sleep(3600)


if __name__ == "__main__":
    main()
