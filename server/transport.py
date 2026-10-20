"""Transports carry VDA5050 messages between dispatcher and robots.

One ABC, two roles: the dispatcher publishes orders / consumes states,
each robot consumes its orders / publishes states. MemoryTransport wires
everything in-process (local sim, tests); MqttTransport does the same over
an MQTT broker (deployed mode) — dispatcher code never knows which one.
"""
from __future__ import annotations

from abc import ABC, abstractmethod
from collections.abc import Callable
from typing import Any

from lib.vda5050 import Order, State

OrderHandler = Callable[[str, Order], None]
StateHandler = Callable[[str, State], None]


class Transport(ABC):
    @abstractmethod
    def publish_order(self, serial: str, order: Order) -> None: ...

    @abstractmethod
    def publish_state(self, serial: str, state: State) -> None: ...

    @abstractmethod
    def on_order(self, handler: OrderHandler) -> None: ...

    @abstractmethod
    def on_state(self, handler: StateHandler) -> None: ...

    def start(self) -> None: ...

    def stop(self) -> None: ...


class MemoryTransport(Transport):
    """Direct in-process wiring (thread-safe enough for the asyncio sim)."""

    def __init__(self) -> None:
        self._order_handlers: dict[str, OrderHandler] = {}
        self._state_handler: StateHandler | None = None

    def register_robot(self, serial: str, handler: OrderHandler) -> None:
        self._order_handlers[serial] = handler

    def unregister_robot(self, serial: str) -> None:
        self._order_handlers.pop(serial, None)

    def publish_order(self, serial: str, order: Order) -> None:
        handler = self._order_handlers.get(serial)
        if handler:
            handler(serial, order)

    def publish_state(self, serial: str, state: State) -> None:
        if self._state_handler:
            self._state_handler(serial, state)

    def on_order(self, handler: OrderHandler) -> None:
        raise NotImplementedError("robots register via register_robot()")

    def on_state(self, handler: StateHandler) -> None:
        self._state_handler = handler


class MqttTransport(Transport):
    """VDA5050 over MQTT: uagv/<serial>/order (down), uagv/<serial>/state (up)."""

    def __init__(self, host: str, port: int = 1883, client_id: str = "dispatcher"):
        import paho.mqtt.client as mqtt  # local import: sim stays importable without paho

        self._order_handler: OrderHandler | None = None
        self._state_handler: StateHandler | None = None
        self._mqtt = mqtt.Client(
            mqtt.CallbackAPIVersion.VERSION2, client_id=client_id, clean_session=None
        )
        self._mqtt.on_connect = self._on_connect
        self._mqtt.on_message = self._on_message
        self._host, self._port = host, port

    def _on_connect(self, client: Any, userdata: Any, flags: Any, reason_code: Any, properties: Any = None) -> None:
        client.subscribe("uagv/+/order")
        client.subscribe("uagv/+/state")

    def _on_message(self, client: Any, userdata: Any, msg: Any) -> None:
        parts = msg.topic.split("/")
        if len(parts) != 3:
            return
        _, serial, kind = parts
        try:
            if kind == "order" and self._order_handler:
                self._order_handler(serial, Order.model_validate_json(msg.payload))
            elif kind == "state" and self._state_handler:
                self._state_handler(serial, State.model_validate_json(msg.payload))
        except Exception:
            pass  # malformed wire data must never kill the client thread

    def publish_order(self, serial: str, order: Order) -> None:
        self._mqtt.publish(f"uagv/{serial}/order", order.model_dump_json(by_alias=True, exclude_none=True), qos=1)

    def publish_state(self, serial: str, state: State) -> None:
        self._mqtt.publish(f"uagv/{serial}/state", state.model_dump_json(by_alias=True, exclude_none=True), qos=1)

    def on_order(self, handler: OrderHandler) -> None:
        self._order_handler = handler

    def on_state(self, handler: StateHandler) -> None:
        self._state_handler = handler

    def start(self) -> None:
        self._mqtt.connect(self._host, self._port)
        self._mqtt.loop_start()

    def stop(self) -> None:
        self._mqtt.loop_stop()
        self._mqtt.disconnect()
