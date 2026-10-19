"""Background MQTT client for the Streamlit GUI (singleton via st.cache_resource)."""
from __future__ import annotations

import json
import threading

import paho.mqtt.client as mqtt

from common.vda5050 import msgs

CONTROL_TOPIC = "j_okey/control"
WORLD_TOPIC = "j_okey/world"
FLEET_TOPIC = "j_okey/fleet"


class GuiMqtt:
    def __init__(self, host: str = "mosquitto"):
        self.world: dict = {}
        self.fleet: list[dict] = []
        self.robots: dict[str, dict] = {}
        self.connections: dict[str, str] = {}
        self.lock = threading.Lock()
        self.mq = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2, client_id="gui")
        self.mq.on_connect = self._on_connect
        self.mq.on_message = self._on_message
        self.mq.connect(host, 1883, keepalive=30)
        self.mq.loop_start()

    def _on_connect(self, client, userdata, flags, reason_code, *args):
        client.subscribe(WORLD_TOPIC, qos=1)
        client.subscribe(FLEET_TOPIC, qos=0)
        client.subscribe(msgs.topics_for("+")["state"], qos=0)
        client.subscribe(f"{msgs.INTERFACE}/{msgs.TOPIC_VERSION}/{msgs.MANUFACTURER}/+/connection", qos=1)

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
            elif m.topic.endswith("/connection"):
                self.connections[data.get("serialNumber", "")] = data.get("connectionState", "")
            elif m.topic.endswith("/state"):
                sn = data.get("serialNumber", "")
                if sn:
                    self.robots[sn] = data

    def snapshot(self) -> dict:
        with self.lock:
            return {
                "world": self.world,
                "fleet": self.fleet,
                "robots": dict(self.robots),
                "connections": dict(self.connections),
            }

    def control(self, payload: dict) -> None:
        self.mq.publish(CONTROL_TOPIC, json.dumps(payload), qos=1)

    def instant_action(self, robot: str, action: str, params: dict | None = None) -> None:
        body = {"actionType": action}
        if params:
            body["actionParameters"] = [{"key": k, "value": v} for k, v in params.items()]
        self.mq.publish(msgs.topics_for(robot)["instantActions"],
                        json.dumps({"actions": [body]}), qos=0)
