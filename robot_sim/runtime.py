"""Robot runtime: shared sim world+agent with an embedded MQTT client.

ROS-free so it is unit-testable anywhere; robot_sim/node.py is the thin
rclpy shell around this. One process, one container: VDA5050 orders arrive
on uagv/<serial>/order, states leave on uagv/<serial>/state. Pose and
program progress are checkpointed (15 Hz) so a container restart resumes
mid-task from the last position and rotation.
"""
import json
import threading
import time
from pathlib import Path

from lib.agent import RobotAgent
from lib.models import MapGraph
from lib.rpc import Confirm, Control, Program, Say, State
from lib.world import Body, PhysicalWorld

try:
    import paho.mqtt.client as mqtt  # only needed for real deployments
except ImportError:  # pragma: no cover - tests inject fakes
    mqtt = None  # type: ignore[assignment]


class RobotRuntime:
    def __init__(self, serial: str, map_file: str, init_x: float, init_y: float,
                 mqtt_host: str = "mosquitto", mqtt_port: int = 1883, client=None,
                 state_file: str | Path = "/tmp/j_okey_state.json"):
        self.serial = serial
        self.map = MapGraph.load(map_file)
        self.world = PhysicalWorld(self.map.bounds)
        self.body = self.world.add_body(Body(init_x, init_y))
        nearest = min(self.map.nodes,
                      key=lambda n: (n.x - init_x) ** 2 + (n.y - init_y) ** 2)
        self.agent = RobotAgent(serial, self.body, self.map, self._publish_state)
        self.agent.set_last_known_node(nearest.id)
        self._state_file = Path(state_file)
        self._restore()
        self._lock = threading.Lock()
        self._host, self._port = mqtt_host, mqtt_port
        self._external = client is not None
        if client is not None:
            self._client = client
        else:
            assert mqtt is not None, "paho-mqtt not installed"
            # persistent session + fast reconnect: an iptables-flapped link
            # (the 'unstable' demo) must not strand the robot for minutes
            self._client = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2,
                                       client_id=serial, clean_session=False)
            self._client.reconnect_delay_set(1, 2)

    # --- lifecycle ---------------------------------------------------------
    def start(self) -> None:
        if self._external:
            return
        self._client.on_connect = self._on_connect
        self._client.on_message = self._on_message
        # the broker may come up after us (pod startup order): retry briefly
        last_error: Exception | None = None
        for _ in range(30):
            try:
                self._client.connect(self._host, self._port)
                self._client.loop_start()
                return
            except Exception as e:  # noqa: BLE001 - keep retrying any socket error
                last_error = e
                time.sleep(1.0)
        raise RuntimeError(f"cannot reach MQTT broker at {self._host}:{self._port}: {last_error}")

    def stop(self) -> None:
        if not self._external and self._client is not None:
            self._client.loop_stop()
            self._client.disconnect()

    def _on_connect(self, client, userdata, flags, reason_code, properties=None) -> None:
        client.subscribe(f"uagv/{self.serial}/program", qos=1)
        client.subscribe(f"uagv/{self.serial}/confirm", qos=1)
        client.subscribe(f"uagv/{self.serial}/control", qos=1)
        client.subscribe(f"uagv/{self.serial}/say", qos=0)  # fire-and-forget

    def _on_message(self, client, userdata, msg) -> None:
        if msg.topic.endswith("/confirm"):
            self.on_wire_confirm(msg.payload)
        elif msg.topic.endswith("/control"):
            self.on_wire_control(msg.payload)
        elif msg.topic.endswith("/say"):
            self.on_wire_say(msg.payload)
        else:
            self.on_wire_program(msg.payload)

    # --- wire ---------------------------------------------------------------
    def on_wire_program(self, payload: bytes | str) -> None:
        """Entry point for validated Program JSON from the broker."""
        try:
            program = Program.model_validate_json(payload)
        except Exception:
            return  # malformed wire data must never kill the callback thread
        with self._lock:
            self.agent.receive_program(self.serial, program)

    def on_wire_confirm(self, payload: bytes | str) -> None:
        """Entry point for Confirm JSON from the broker."""
        try:
            confirm = Confirm.model_validate_json(payload)
        except Exception:
            return
        with self._lock:
            self.agent.on_confirm(confirm.node_id)

    def on_wire_control(self, payload: bytes | str) -> None:
        """Entry point for Control JSON from the broker (WASD teleop)."""
        try:
            control = Control.model_validate_json(payload)
        except Exception:
            return
        with self._lock:
            self.agent.receive_control(control)

    def on_wire_say(self, payload: bytes | str) -> None:
        """Entry point for Say JSON from the broker (speech bubble, QoS 0:
        a delivery lost to a flapping link is simply gone)."""
        try:
            say = Say.model_validate_json(payload)
        except Exception:
            return
        with self._lock:
            self.agent.receive_say(say.text)

    def _publish_state(self, state: State) -> None:
        assert self._client is not None, "start() before ticking"
        self._client.publish(
            f"uagv/{self.serial}/state",
            state.model_dump_json(by_alias=True, exclude_none=True), qos=1)
        self._save(state)

    # --- checkpoint ------------------------------------------------------------
    def _save(self, state: State) -> None:
        pos = state.agv_position
        data = {"x": pos.x, "y": pos.y, "theta": pos.theta,
                **self.agent.checkpoint()}
        tmp = self._state_file.with_suffix(".tmp")  # atomic on POSIX rename
        tmp.write_text(json.dumps(data))
        tmp.replace(self._state_file)

    def _restore(self) -> None:
        try:
            data = json.loads(self._state_file.read_text())
        except (OSError, ValueError):
            return  # no/rotten checkpoint: fresh start
        self.body.x, self.body.y = data["x"], data["y"]
        self.body.heading = data["theta"]
        self.agent.restore(data)

    # --- simulation -----------------------------------------------------------
    def tick(self, dt: float) -> None:
        with self._lock:
            self.world.step(dt)
            self.agent.tick(dt)

    def status_json(self) -> str:
        return json.dumps(self.agent.build_state().wire())
