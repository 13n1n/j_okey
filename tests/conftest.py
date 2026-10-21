"""Shared test doubles. The robot side (containers + MQTT) is out of scope
for server tests: the broker client is a Mock, the factory is a fake, and
MqttTransport.publish_program is patched to echo program acceptance the
way a real robot would over the wire.
"""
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


class FakeRobotFactory:
    """Stands in for PodmanRobotFactory: no containers, no broker."""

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

    def destroy(self, serial: str) -> None:
        self.dispatcher.remove_robot(serial)


def install_fake_robots(mp):
    """Point the server's out-of-scope dependencies at fakes; returns app."""
    import server.api as api_mod
    import server.main as main_mod
    from server.dispatcher import Dispatcher

    Dispatcher._instances = {}  # fresh memoized singleton per app
    mp.setattr(api_mod, "MAP", MapGraph.load("map/normal.json"))
    mp.setattr("server.dispatcher.connect_broker", lambda *a, **k: Mock())

    def echo(self, program):
        d = Dispatcher(api_mod.MAP.name, map_graph=api_mod.MAP)
        robot = d.map.robots.get(self.serial)
        if robot is not None:  # robot gets the program, echoes acceptance/cancel
            d._on_state(self.serial, robot.state.model_copy(
                update={"program_id": program.program_id}))

    mp.setattr(MqttTransport, "publish_program", echo)
    mp.setattr(api_mod, "PodmanRobotFactory", FakeRobotFactory)
    return main_mod.create_app()


@pytest.fixture
def app(monkeypatch):
    return install_fake_robots(monkeypatch)


@pytest.fixture
def client(app):
    from fastapi.testclient import TestClient
    with TestClient(app) as c:
        yield c
