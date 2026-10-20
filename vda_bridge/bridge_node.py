#!/usr/bin/env python3
"""VDA5050 bridge: ROS 2 topics of one robot <-> MQTT uagv/v2.0 topics.

Runs as a second container in the robot's pod. ROS side stays on pod-local
DDS (ROS_LOCALHOST_ONLY=1), MQTT side talks to the broker on the warehouse
network. Queues decouple the paho thread from the rclpy executor.
"""
from __future__ import annotations

import json
import os
import re
import queue
import sys
import threading

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from std_msgs.msg import String

import paho.mqtt.client as mqtt

sys.path.insert(0, "/app")
from common.procstats import ProcStatsSampler
from common.vda5050 import msgs

STATE_HZ = 10.0
TELEMETRY_TOPIC = "j_okey/telemetry/"


class BridgeNode(Node):
    def __init__(self):
        super().__init__("vda_bridge")
        self.name = os.environ.get("ROBOT_NAME", "robot-1")
        self.topics = msgs.topics_for(self.name)
        self.topic_ns = "/" + re.sub(r"[^a-zA-Z0-9_]", "_", self.name)
        self.header = 0
        self.mqtt_tx: queue.Queue = queue.Queue()
        self.ros_tx: queue.Queue = queue.Queue()
        self.last_state: dict = {}

        qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)
        self.pub_order = self.create_publisher(String, f"{self.topic_ns}/cmd_order", qos)
        self.pub_action = self.create_publisher(String, f"{self.topic_ns}/cmd_action", qos)
        self.create_subscription(String, f"{self.topic_ns}/status", self.on_status, qos)
        self.create_subscription(String, f"{self.topic_ns}/events", self.on_event, qos)

        self.mq = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2, client_id=f"bridge-{self.name}")
        conn = msgs.make_connection(self.name, self._hdr(), "OFFLINE")
        self.mq.will_set(self.topics["connection"], msgs.encode(conn), qos=1, retain=True)
        self.mq.on_connect = self.on_connect
        self.mq.on_message = self.on_message
        self.mq.connect(os.environ.get("MQTT_HOST", "mosquitto"), 1883, keepalive=30)
        self.mq.loop_start()
        ProcStatsSampler(1.0, self._publish_own_telemetry).start()

        self.create_timer(1.0, self.push_telemetry)
        self.create_timer(1.0 / STATE_HZ, self.push_state)
        self.create_timer(0.02, self.drain_ros_tx)
        self.get_logger().info(f"bridge for '{self.name}' started")

    def _hdr(self) -> int:
        self.header += 1
        return self.header

    # --- MQTT side ---------------------------------------------------------
    def on_connect(self, client, userdata, flags, reason_code, *args):
        client.publish(self.topics["connection"],
                       msgs.encode(msgs.make_connection(self.name, self._hdr(), "ONLINE")),
                       qos=1, retain=True)
        client.subscribe(self.topics["order"], qos=1)
        client.subscribe(self.topics["instantActions"], qos=0)
        self.get_logger().info("mqtt connected")

    def on_message(self, client, userdata, m):
        try:
            data = msgs.decode(m.payload)
        except json.JSONDecodeError:
            return
        if m.topic == self.topics["order"]:
            points = [
                {"nodeId": n["nodeId"], "x": n["nodePosition"]["x"], "y": n["nodePosition"]["y"]}
                for n in data.get("nodes", [])
            ]
            if points:
                out = {
                    "orderId": data["orderId"],
                    "orderUpdateId": data.get("orderUpdateId", 0),
                    "points": points,
                }
                if data.get("program"):
                    out["program"] = data["program"]
                self.ros_tx.put(("order", json.dumps(out)))
        elif m.topic == self.topics["instantActions"]:
            for action in data.get("actions", []):
                params = {p["key"]: p["value"] for p in action.get("actionParameters", [])}
                atype = action["actionType"]
                if atype == "manualDrive":
                    cmd = {"action": "manualDrive",
                           "direction": params.get("direction", "forward"),
                           "durationMs": int(params.get("durationMs", 500))}
                else:
                    cmd = {"action": atype}
                self.ros_tx.put(("action", json.dumps(cmd)))

    # --- ROS side ----------------------------------------------------------
    def _publish_own_telemetry(self, proc: dict) -> None:
        self.mq.publish(TELEMETRY_TOPIC + f"{self.name}-bridge", json.dumps(proc), qos=0)

    def push_telemetry(self) -> None:
        sim_proc = self.last_state.get("proc")
        if sim_proc:
            self.mq.publish(TELEMETRY_TOPIC + f"{self.name}-sim", json.dumps(sim_proc), qos=0)

    def on_status(self, msg: String) -> None:
        self.last_state = json.loads(msg.data)

    def on_event(self, msg: String) -> None:
        """Per-part execution report: relay to MQTT immediately."""
        ev = json.loads(msg.data)
        ev["serialNumber"] = self.name
        self.mq.publish(self.topics["events"], json.dumps(ev), qos=1)

    def push_state(self) -> None:
        if not self.last_state:
            return
        s = self.last_state
        state_msg = msgs.make_state(
            self.name, self._hdr(),
            order_id=s.get("orderId", ""),
            order_update_id=s.get("orderUpdateId", 0),
            last_node_id=s.get("lastNodeId", ""),
            x=s["x"], y=s["y"], theta=s["theta"],
            driving=s.get("state") in ("moving", "returning") and not s.get("paused"),
            paused=bool(s.get("paused")),
            operating_mode=s.get("operatingMode", "AUTOMATIC"),
            errors=s.get("errors", []),
            distance_since_last_node=s.get("distanceSinceLastNode", 0.0),
            vx=s.get("vx", 0.0), wz=s.get("wz", 0.0),
            part_index=s.get("partIndex", 0),
            program_parts=s.get("programParts", 0),
        )
        self.mq.publish(self.topics["state"], msgs.encode(state_msg), qos=0)

    def drain_ros_tx(self) -> None:
        while True:
            try:
                kind, payload = self.ros_tx.get_nowait()
            except queue.Empty:
                return
            if kind == "order":
                self.pub_order.publish(String(data=payload))
            else:
                self.pub_action.publish(String(data=payload))


def main() -> None:
    rclpy.init()
    node = BridgeNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.mq.loop_stop()
        node.mq.disconnect()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
