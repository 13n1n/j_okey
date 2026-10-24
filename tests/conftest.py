"""Shared test doubles. The robot side (containers + MQTT) is out of scope
for server tests: the broker client is a Mock, the factory is a fake, and
MqttTransport.publish_program is patched to echo program acceptance the
way a real robot would over the wire.
"""
import time
import uuid
from unittest.mock import Mock

import pytest

from lib.models import MapGraph
from lib.rpc import AgvPosition, State
from server.transport import MqttTransport


@pytest.fixture(autouse=True)
def _no_broker(monkeypatch):
    """No dispatcher ever touches a real broker, in any test."""
    monkeypatch.setattr("server.dispatcher.connect_broker", lambda *a, **k: Mock())


WIRE_CONTROLS: dict[str, list[dict]] = {}  # serial -> Control wire dicts published


class FakeRobotFactory:
    """Stands in for PodmanRobotFactory: no containers, no broker."""

    spawned: dict[str, float] = {}  # serial -> creation time (class: fakes are per-request)
    cleaned = False

    def __init__(self, dispatcher, map_graph, map_name: str = "normal",
                 mqtt_host: str = "mosquitto") -> None:
        self.dispatcher = dispatcher
        self.map = map_graph

    def create(self, serial: str, node_id: str) -> None:
        node = self.map.node(node_id)
        self.dispatcher.register(serial, node_id)
        # first telemetry, as a real node would report after startup
        self.dispatcher._on_state(serial, State(
            serial_number=serial, last_node_id=node_id,
            agv_position=AgvPosition(x=node.x, y=node.y, theta=0.0)))
        FakeRobotFactory.spawned[serial] = time.monotonic()

    def destroy(self, serial: str) -> None:
        self.dispatcher.remove_robot(serial)
        FakeRobotFactory.spawned.pop(serial, None)

    @classmethod
    def cleanup(cls) -> None:
        cls.cleaned = True
        cls.spawned = {}  # the label sweep takes every pod with it

    @classmethod
    def stats(cls) -> list[dict]:
        now = time.monotonic()
        return [{"pod": s, "cpuFreePct": 97.0, "ramFreePct": 64.0,
                 "running": True, "uptime": f"{int(now - t)}s"}
                for s, t in sorted(cls.spawned.items())]


class FakeLinkFlapper:
    """Stands in for LinkFlapper: no iptables, no podman, no threads."""

    toggled: dict[str, bool] = {}  # serial -> unstable flag (class: fakes are per-request)

    def __init__(self, dispatcher) -> None:
        self.dispatcher = dispatcher

    def toggle(self, serial: str, on: bool) -> None:
        with self.dispatcher._lock:  # mirror the real one: flag the robot,
            robot = self.dispatcher.map.robots.get(serial)  # 404 for ghosts
            if robot is None:
                raise ValueError(f"no such robot {serial!r}")
            robot.unstable = on
        self.toggled[serial] = on

    @classmethod
    def stop(cls, serial: str) -> None:
        cls.toggled.pop(serial, None)

    @classmethod
    def stop_all(cls) -> None:
        cls.toggled.clear()


def install_fake_robots(mp):
    """Point the server's out-of-scope dependencies at fakes; returns app."""
    import server.api as api_mod
    import server.main as main_mod
    from server.dispatcher import Dispatcher

    Dispatcher._instances = {}  # fresh memoized singleton per app
    FakeRobotFactory.spawned = {}
    FakeRobotFactory.cleaned = False
    FakeLinkFlapper.toggled = {}
    WIRE_CONTROLS.clear()
    mp.setattr(api_mod, "MAP", MapGraph.load("map/normal.json"))
    mp.setattr("server.dispatcher.connect_broker", lambda *a, **k: Mock())

    def echo(self, program):
        d = Dispatcher(api_mod.MAP.name, map_graph=api_mod.MAP)
        robot = d.map.robots.get(self.serial)
        if robot is not None:  # robot gets the program, echoes acceptance/cancel
            d._on_state(self.serial, robot.state.model_copy(
                update={"program_id": program.program_id, "gated": False,
                        "part_index": 0}))

    def record_control(self, control):
        WIRE_CONTROLS.setdefault(self.serial, []).append(control.wire())

    mp.setattr(MqttTransport, "publish_program", echo)
    mp.setattr(MqttTransport, "publish_control", record_control)
    mp.setattr(api_mod, "PodmanRobotFactory", FakeRobotFactory)
    mp.setattr(api_mod, "LinkFlapper", FakeLinkFlapper)
    return main_mod.create_app()


@pytest.fixture
def app(monkeypatch):
    return install_fake_robots(monkeypatch)


@pytest.fixture
def client(app):
    from fastapi.testclient import TestClient
    with TestClient(app) as c:
        yield c
