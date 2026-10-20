"""RobotRuntime tests: wire-in / sim / state-out, no broker, no ROS."""
import json

import pytest

from lib.models import MapGraph
from lib.rpc import Part, Program
from robot_sim.runtime import RobotRuntime
from lib.world import TICK

MAP = "map/normal.json"


class FakeMqtt:
    def __init__(self):
        self.published: list[tuple[str, str]] = []

    def publish(self, topic, payload, qos=0):
        self.published.append((topic, payload))

    def subscribe(self, *a, **k):
        pass

    def loop_start(self):
        pass

    def loop_stop(self):
        pass

    def disconnect(self):
        pass

    def connect(self, *a, **k):
        pass


@pytest.fixture
def rig():
    client = FakeMqtt()
    rt = RobotRuntime("rob-1", MAP, init_x=2.5, init_y=2.5, client=client)
    return rt, client


def program_json():
    return Program(program_id="t9", serial_number="rob-1", parts=[
        Part(op="move", meters=1.0, node="n23"),
        Part(op="grab", seconds=0.5),
    ]).model_dump_json(by_alias=True, exclude_none=True)


def test_program_roundtrip_through_runtime(rig):
    rt, client = rig
    rt.on_wire_program(program_json())
    for _ in range(int(10 / TICK)):
        rt.tick(TICK)
    states = [json.loads(p) for t, p in client.published if t == "uagv/rob-1/state"]
    assert states, "no state ever published"
    assert states[-1]["programId"] == ""  # program finished
    assert states[-1]["lastNodeId"] == "n23"


def test_malformed_payload_ignored(rig):
    rt, client = rig
    rt.on_wire_program('{"programId": "x", "parts": "garbage"}')
    rt.tick(TICK)
    states = [json.loads(p) for t, p in client.published]
    assert states and all(s["errors"] == [] for s in states)  # no crash, no error states


def test_status_json_shape(rig):
    rt, _ = rig
    st = json.loads(rt.status_json())
    assert st["serialNumber"] == "rob-1"
    assert st["lastNodeId"] == "n22"  # (2.5, 2.5) is node n22
    assert "agvPosition" in st


def test_real_paho_client_constructible():
    rt = RobotRuntime("rob-2", MAP, 1.0, 1.0)  # creates real paho client, no connect
    assert rt._client is not None
