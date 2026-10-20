#!/usr/bin/env python3
"""Order orchestrator / dispatcher (plain Python3 + MQTT, VDA5050 master control).

- one static program per robot (go forward 1 / turn +-90 / wait S parts),
  planned by a space-time A* against interval reservations: paths never
  intersect in space-time, scheduled waits let robots pass each other,
  and the executed tail of a route is released (never carried)
- per-part completion events re-anchor schedules to actual execution and
  trigger replans on drift; robots blindly execute their program
- blocks the graph around stuck or offline robots, collision watch
  (proximity -> pause both, staged resume)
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
from orchestrator.planner import (DROP_AFTER, TimeTable, bridge_stand,
                                  commit_plan, far_targets,
                                  heading_from_theta, part_dur,
                                  plan_program, standing, TokenBucket)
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
LOG_TOPIC = "j_okey/log"
LOOP_HZ = 5.0
LINK_DELAY = 0.35       # assumed order->robot latency (schedule anchor margin)
COLLISION_DIST = 0.5    # < one edge hop: adjacent-node robots are not "in contact"
COLLISION_CLEAR = 0.75
STALL_GRACE = 1.5       # idle-but-program-incomplete seconds before dropping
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
        self.table = TimeTable()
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
        client.subscribe(msgs.topics_for("+")["events"], qos=1)
        client.subscribe(f"{msgs.INTERFACE}/{msgs.TOPIC_VERSION}/{msgs.MANUFACTURER}/+/connection", qos=1)
        client.subscribe(CONTROL_TOPIC, qos=1)
        client.subscribe(CONSOLE_IN, qos=1)
        self.publish_world()
        client.publish(LOG_TOPIC, "orchestrator online", qos=0)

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
        serial = str(data.get("serialNumber", ""))
        if not serial:
            return
        now = time.time()
        # ghost gate: dying pods keep publishing for a few seconds after
        # change_map/kill; ignore serials nobody spawned or tracks anymore
        with self.lock:
            if serial not in self.pod_names and serial not in self.fleet.robots:
                return
        if m.topic.endswith("/events"):
            with self.lock:
                self.on_robot_event(serial, data, now)
            return
        if msgs.validate(data):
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
            self.table = TimeTable()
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
            self.table.drop_owner(name)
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
                    self.table.expire(now)
                    self.check_stuck()
                    self.check_collisions()
                    self.tick_programs(now)
                    self.director.tick(self.fleet, self.start_route, now)
                    self.dark_workshop()
                    self.park_idle(now)
                    self.tick_events(now)
                    if now - pub_at > 1.0:
                        self.publish_system()
                        pub_at = now
            except Exception as exc:  # one bad robot must not kill dispatching
                print(f"control_loop error: {exc!r}", flush=True)

    # --- static program lifecycle -------------------------------------------
    def robot_node(self, r) -> str:
        node = r.state.get("lastNodeId", "")
        if node not in self.graph.nodes:
            pos = r.state.get("mobileRobotPosition", {})
            node = self.graph.nearest_node(pos.get("x", 0.0), pos.get("y", 0.0))
        return node

    def robot_heading(self, r) -> int:
        return heading_from_theta(r.state.get("mobileRobotPosition", {}).get("theta", 0.0))

    def start_route(self, serial: str, target: str, purpose: str,
                    meta: dict | None = None) -> bool:
        """Space-time plan serial->target and forge ONE static program."""
        r = self.fleet.robots.get(serial)
        if r is None or target not in self.graph.nodes:
            return False
        node = self.robot_node(r)
        if node not in self.graph.nodes:
            return False
        now = time.time()
        t0 = now + LINK_DELAY
        plan = plan_program(self.graph, node, target, self.robot_heading(r),
                            self.table, serial, t0)
        if plan is None:
            return False
        self._install_plan(r, node, plan, now, purpose, meta)
        return True

    def _install_plan(self, r, node: str, plan: dict, now: float,
                      purpose: str, meta: dict | None) -> None:
        serial = r.serial
        t0 = now + LINK_DELAY
        self.table.drop_owner(serial)
        bridge_stand(self.table, node, serial, now, t0)  # robot stands here now
        commit_plan(self.table, serial, plan["nodes"], plan["program"], t0, from_part=0)
        self.order_seq += 1
        order_id = f"rt-{self.order_seq}"
        payload = msgs.make_order(
            serial, self._hdr(), order_id, 0,
            [{"nodeId": n, "x": self.graph.nodes[n]["x"], "y": self.graph.nodes[n]["y"]}
             for n in plan["nodes"]],
            program=plan["program"])
        self.mq.publish(msgs.topics_for(serial)["order"], msgs.encode(payload), qos=1)
        r.route = plan["nodes"]
        r.route_purpose = purpose
        r.route_meta = meta or {}
        r.program = plan["program"]
        r.plan_t0 = t0
        r.part_index = 0
        r.last_order_id = order_id
        r.wait_since = None
        r.paused_since = None
        r.parked = False

    def drop_route(self, r, notify_director: bool = True) -> None:
        if r.route_purpose == "mission" and notify_director:
            self.director.on_route_lost(r)
        if r.online and not r.stuck() and \
                r.state.get("operatingMode") != "MANUAL":
            self.send_action(r.serial, "stop")  # cancel a possibly-live program
        r.route = None
        r.route_purpose = ""
        r.route_meta = {}
        r.program = []
        r.part_index = 0
        r.wait_since = None
        r.paused_since = None
        self.table.drop_owner(r.serial)

    def on_robot_event(self, serial: str, ev: dict, now: float) -> None:
        """Per-part reports: re-anchor the schedule to actual execution,
        release the executed tail, replan if drift broke someone's plan."""
        r = self.fleet.robots.get(serial)
        if r is None or r.route is None:
            return
        etype = ev.get("type", "")
        if etype == "wallStop":
            self.drop_route(r)
            self.mq.publish(LOG_TOPIC, f"{serial}: wall stop, route dropped", qos=0)
            return
        if etype not in ("partDone", "orderDone"):
            return
        if ev.get("orderId") and ev["orderId"] != r.last_order_id:
            return  # stale event from a replaced program
        k = int(ev.get("partIndex", r.part_index))
        if k + 1 <= r.part_index:
            return  # duplicate delivery (QoS 1 is at-least-once)
        if etype == "partDone" and k >= len(r.program):
            return
        r.part_index = (k + 1) if etype == "partDone" else len(r.program)
        if r.part_index < len(r.program):
            # robot starts part k+1 right now: shift the schedule anchor
            planned_end = r.plan_t0 + _rel_end(r.program, r.part_index - 1)
            r.plan_t0 += now - planned_end
            self.table.drop_owner_from(serial, now)
            commit_plan(self.table, serial, r.route, r.program,
                        r.plan_t0, from_part=r.part_index)
            if self.table.overlaps_others(serial):
                self._recover(r, now)  # drift conflict: replan or pause
        else:
            self._arrive(r)

    def _arrive(self, r) -> None:
        """Program finished: release the whole route, fire callbacks."""
        purpose, meta = r.route_purpose, r.route_meta
        self.drop_route(r, notify_director=False)
        if purpose == "park":
            r.parked = True
        elif purpose == "mission":
            self.director.on_arrive(r, meta)

    def _recover(self, r, now: float) -> None:
        """Schedule conflict (drift/pause): replan remaining route from here,
        else pause the robot on its node and retry from the loop."""
        node = self.robot_node(r)
        if self._replan(r, node, now):
            return
        self.send_action(r.serial, "pauseOrder")
        r.paused_since = now
        self.mq.publish(LOG_TOPIC, f"{r.serial}: paused (schedule conflict)", qos=0)

    def _replan(self, r, node: str, now: float) -> bool:
        if r.route is None or node not in self.graph.nodes:
            return False
        plan = plan_program(self.graph, node, r.route[-1], self.robot_heading(r),
                            self.table, r.serial, now + LINK_DELAY)
        if plan is None:
            return False
        if not plan["program"]:  # already at goal
            self._arrive(r)
            return True
        self._install_plan(r, node, plan, now, r.route_purpose, r.route_meta)
        return True

    def send_action(self, serial: str, action: str) -> None:
        self.mq.publish(msgs.topics_for(serial)["instantActions"],
                        msgs.encode(msgs.make_instant_actions(
                            serial, self._hdr(), [{"actionType": action}])), qos=0)

    def tick_programs(self, now: float) -> None:
        """Program supervisor: standing claims, lost programs, pause recovery."""
        for r in list(self.fleet.robots.values()):
            node = r.state.get("lastNodeId", "")
            manual = r.state.get("operatingMode") == "MANUAL"
            if r.route is not None and (not r.online or r.stuck() or manual):
                self.drop_route(r)
                continue
            if r.route is None:
                if r.online and node in self.graph.nodes:
                    standing(self.table, node, r.serial, now)
                continue
            if r.in_contact:
                # collision cooldown: paused by check_collisions; keep the
                # node it stands on claimed while its schedule goes stale
                if r.online:
                    n = self.robot_node(r)
                    if n in self.graph.nodes:
                        standing(self.table, n, r.serial, now)
                continue
            # events are qos 1, but re-sync from the 10 Hz state as fallback
            sp = int(r.state.get("partIndex", 0))
            if sp > r.part_index and r.program:
                self.on_robot_event(r.serial, {"type": "partDone",
                                               "orderId": r.last_order_id,
                                               "partIndex": sp - 1}, now)
                if r.route is None:
                    continue
            if r.paused_since is not None:
                # paused by us after a schedule conflict: keep its node claimed
                if r.online:
                    n = self.robot_node(r)
                    if n in self.graph.nodes:
                        standing(self.table, n, r.serial, now)
                if self._replan(r, self.robot_node(r), now):
                    r.paused_since = None
                elif now - r.paused_since > DROP_AFTER:
                    self.drop_route(r)
                continue
            if not r.busy():
                if r.part_index >= len(r.program):
                    self._arrive(r)  # orderDone event was lost
                elif r.wait_since is None:
                    r.wait_since = now
                elif now - r.wait_since > STALL_GRACE:
                    # idle mid-program: the robot lost its order (stop/wall)
                    self.drop_route(r)
            else:
                r.wait_since = None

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
        for r in self.fleet.robots.values():
            if r.route and (r.stuck() or not r.online):
                notify = r.stuck()
                self.drop_route(r, notify_director=notify)
                if r.order_id:
                    r.order_id = ""
                    r.goal = ""

    def check_collisions(self) -> None:
        """Safety net (plans are conflict-free; this catches physics drift):
        proximity -> pause both, staged resume, back-off asymmetry."""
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
                            self.send_action(r.serial, "pauseOrder")
                        loser = min(a, b, key=lambda r: r.serial)
                        loser.collided_until = now + 2.0  # one resumes later
                elif d >= COLLISION_CLEAR and (a.in_contact or b.in_contact):
                    for r in (a, b):
                        if r.in_contact and now >= r.collided_until:
                            r.in_contact = False
                            if r.route is not None and r.paused_since is None:
                                self.send_action(r.serial, "resumeOrder")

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
                start = self.robot_node(r)
                candidates = [n for n in far_targets(self.graph, start)
                              if self.graph.node_type(n) not in ("parking", "shelf", "recorder")]
                if not candidates:
                    continue
                goal = random.choice(candidates)
                if self.start_route(r.serial, goal, "wander"):
                    r.goal = goal
        # queue maps: events drive the motion, idle robots park after 5 s
        self.mq.publish(FLEET_TOPIC, json.dumps(self.fleet.summary()), qos=0)


def _rel_end(program: list[dict], k: int) -> float:
    """End time of part k relative to the schedule anchor."""
    return sum(part_dur(p) for p in program[:k + 1])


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
