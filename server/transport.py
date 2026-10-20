"""Transports carry RPC programs (dispatcher -> robot) and State messages
(robot -> dispatcher). MemoryTransport wires everything in-process (local
sim, tests); MqttTransport does the same over an MQTT broker (deployed
mode) — dispatcher code never knows which one.
"""
from __future__ import annotations

from abc import ABC, abstractmethod
from collections.abc import Callable
from typing import Any

from lib.rpc import Program, State

ProgramHandler = Callable[[str, Program], None]
StateHandler = Callable[[str, State], None]


class Transport(ABC):
    @abstractmethod
    def publish_program(self, serial: str, program: Program) -> None: ...

    @abstractmethod
    def publish_state(self, serial: str, state: State) -> None: ...

    @abstractmethod
    def register_robot(self, serial: str, handler: ProgramHandler) -> None: ...

    @abstractmethod
    def unregister_robot(self, serial: str) -> None: ...

    @abstractmethod
    def on_state(self, handler: StateHandler) -> None: ...

    def start(self) -> None: ...

    def stop(self) -> None: ...


class MemoryTransport(Transport):
    """Direct in-process wiring."""

    def __init__(self) -> None:
        self._program_handlers: dict[str, ProgramHandler] = {}
        self._state_handler: StateHandler | None = None

    def register_robot(self, serial: str, handler: ProgramHandler) -> None:
        self._program_handlers[serial] = handler

    def unregister_robot(self, serial: str) -> None:
        self._program_handlers.pop(serial, None)

    def publish_program(self, serial: str, program: Program) -> None:
        handler = self._program_handlers.get(serial)
        if handler:
            handler(serial, program)

    def publish_state(self, serial: str, state: State) -> None:
        if self._state_handler:
            self._state_handler(serial, state)

    def on_state(self, handler: StateHandler) -> None:
        self._state_handler = handler


class MqttTransport(Transport):
    """RPC over MQTT: uagv/<serial>/program (down), uagv/<serial>/state (up)."""

    def __init__(self, host: str, port: int = 1883, client_id: str = "dispatcher"):
        import paho.mqtt.client as mqtt  # local import: lib stays importable without paho

        self._state_handler: StateHandler | None = None
        self._mqtt = mqtt.Client(
            mqtt.CallbackAPIVersion.VERSION2, client_id=client_id, clean_session=None
        )
        self._mqtt.on_connect = self._on_connect
        self._mqtt.on_message = self._on_message
        self._host, self._port = host, port

    def _on_connect(self, client: Any, userdata: Any, flags: Any, reason_code: Any,
                    properties: Any = None) -> None:
        client.subscribe("uagv/+/program")
        client.subscribe("uagv/+/state")

    def _on_message(self, client: Any, userdata: Any, msg: Any) -> None:
        parts = msg.topic.split("/")
        if len(parts) != 3 or not self._state_handler:
            return
        _, serial, kind = parts
        try:
            if kind == "program":  # rare: dispatcher-side subscription, ignore
                return
            self._state_handler(serial, State.model_validate_json(msg.payload))
        except Exception:
            pass  # malformed wire data must never kill the client thread

    def register_robot(self, serial: str, handler: ProgramHandler) -> None:
        pass  # robots subscribe to their own topic on their side

    def unregister_robot(self, serial: str) -> None:
        pass

    def publish_program(self, serial: str, program: Program) -> None:
        self._mqtt.publish(f"uagv/{serial}/program",
                           program.model_dump_json(by_alias=True, exclude_none=True), qos=1)

    def publish_state(self, serial: str, state: State) -> None:
        self._mqtt.publish(f"uagv/{serial}/state",
                           state.model_dump_json(by_alias=True, exclude_none=True), qos=1)

    def on_state(self, handler: StateHandler) -> None:
        self._state_handler = handler

    def start(self) -> None:
        self._mqtt.connect(self._host, self._port)
        self._mqtt.loop_start()

    def stop(self) -> None:
        self._mqtt.loop_stop()
        self._mqtt.disconnect()
