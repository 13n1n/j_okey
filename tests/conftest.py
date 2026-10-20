"""Shared test doubles. The robot side (containers + MQTT) is out of scope
for server tests, so a fake factory and the in-process transport stand in.
"""
import uuid

import pytest

from lib.rpc import AgvPosition, State
from server.transport import MemoryTransport


class FakeRobot:
    """Mock robot: instantly accepts programs, reports its spawn node,
    never moves. Tests drive completion via finish()."""

    def __init__(self, serial: str, node_id: str, x: float, y: float,
                 dispatcher) -> None:
        self.serial = serial
        self.dispatcher = dispatcher
        self._node_id, self._x, self._y = node_id, x, y

    def report(self, program_id: str) -> None:
        self.dispatcher._on_state(self.serial, State(
            serial_number=self.serial, program_id=program_id,
            last_node_id=self._node_id,
            agv_position=AgvPosition(x=self._x, y=self._y, theta=0.0)))

    def receive_program(self, serial: str, program) -> None:
        self.report(program.program_id)  # echo acceptance ("" = cancel)

    def finish(self, node_id: str) -> None:
        """Simulate the robot completing its program at `node_id`."""
        node = self.dispatcher.map.node(node_id)
        self._node_id, self._x, self._y = node_id, node.x, node.y
        self.report("")


class FakeRobotFactory:
    """Stands in for PodmanRobotFactory: no containers, no broker."""

    def __init__(self, dispatcher, map_graph, map_name: str = "normal",
                 mqtt_host: str = "mosquitto") -> None:
        self.dispatcher = dispatcher
        self.map = map_graph
        self.robots: dict[str, FakeRobot] = {}

    def create(self, serial: str, node_id: str) -> None:
        node = self.map.node(node_id)
        self.dispatcher.register(serial, node_id)
        robot = self.robots[serial] = FakeRobot(serial, node_id, node.x, node.y,
                                                self.dispatcher)
        # program handler first: the initial report may hand it work at once
        self.dispatcher.transport.register_robot(serial, robot.receive_program)
        robot.report("")

    def destroy(self, serial: str) -> None:
        self.robots.pop(serial, None)
        self.dispatcher.remove_robot(serial)


def install_fake_robots(mp, name: str):
    """Point server.main's out-of-scope dependencies at fakes; returns app."""
    import server.main as main_mod
    mp.setattr(main_mod, "MqttTransport", lambda *a, **k: MemoryTransport())
    mp.setattr(main_mod, "PodmanRobotFactory", FakeRobotFactory)
    return main_mod.create_app(name=name)


@pytest.fixture
def app(monkeypatch):
    return install_fake_robots(monkeypatch, f"api-{uuid.uuid4().hex[:6]}")


@pytest.fixture
def client(app):
    from fastapi.testclient import TestClient
    with TestClient(app) as c:
        yield c
