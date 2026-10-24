"""The one shared MQTT client plus per-robot wires over it: programs and
node-departure confirms go down uagv/<serial>/program and /confirm, WASD
controls down uagv/<serial>/control, say bubbles down uagv/<serial>/say
(QoS 0 — fire-and-forget), telemetry comes up uagv/<serial>/state with a
per-subscription callback (paho message_callback_add).

The shared client uses a persistent session, reconnects fast (the
'unstable link' demo flaps robot streams with iptables) and re-subscribes
every open wire on reconnect: a clean-session reconnect would otherwise
silently blind the dispatcher forever.
"""
import threading
from abc import ABC, abstractmethod

import paho.mqtt.client as mqtt

from lib.rpc import Confirm, Control, Program, Say, State

_state_topics: set[str] = set()  # open wires' <topic>/state subscriptions
_topics_lock = threading.Lock()


def connect_broker(host: str, port: int = 1883):
    """The one shared client for the server process: connected, loop running.

    shortcut: no reconnect retry at startup — compose depends_on covers
    startup order; after that paho's loop reconnects (fast, see above)."""
    client = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2, client_id="dispatcher",
                         clean_session=False)
    client.reconnect_delay_set(1, 2)  # default backoff (up to 128 s) would
    # strand a flapped fleet for minutes
    client.on_connect = lambda c, *a: _resubscribe(c)
    client.connect(host, port)
    client.loop_start()
    return client


def _resubscribe(client) -> None:
    with _topics_lock:
        topics = list(_state_topics)
    for topic in topics:
        client.subscribe(topic, qos=1)


class MqttTransport(ABC):
    """Per-robot wire over the shared client: subscribes <topic>/state,
    parses incoming States, hands them to on_state()."""

    def __init__(self, mqtt_client) -> None:
        self._mqtt = mqtt_client
        with _topics_lock:
            _state_topics.add(f"{self.topic}/state")
        mqtt_client.message_callback_add(f"{self.topic}/state", self._on_message)
        mqtt_client.subscribe(f"{self.topic}/state", qos=1)

    @property
    @abstractmethod
    def topic(self) -> str: ...  # this robot's topic root (uagv/<serial>)

    @abstractmethod
    def on_state(self, state: State) -> None: ...  # wired to the MQTT callback

    def _on_message(self, client, userdata, msg) -> None:
        try:
            self.on_state(State.model_validate_json(msg.payload))
        except Exception:
            pass  # malformed wire data must never kill the loop thread

    def publish_program(self, program: Program) -> None:
        self._mqtt.publish(f"{self.topic}/program",
                           program.model_dump_json(by_alias=True, exclude_none=True), qos=1)

    def publish_confirm(self, node_id: str) -> None:
        self._mqtt.publish(f"{self.topic}/confirm",
                           Confirm(node_id=node_id).model_dump_json(by_alias=True), qos=1)

    def publish_control(self, control: Control) -> None:
        self._mqtt.publish(f"{self.topic}/control",
                           control.model_dump_json(by_alias=True, exclude_none=True), qos=1)

    def publish_say(self, say: Say) -> None:
        self._mqtt.publish(f"{self.topic}/say",
                           say.model_dump_json(by_alias=True), qos=0)

    def close(self) -> None:
        with _topics_lock:
            _state_topics.discard(f"{self.topic}/state")
        self._mqtt.message_callback_remove(f"{self.topic}/state")
        self._mqtt.unsubscribe(f"{self.topic}/state")
