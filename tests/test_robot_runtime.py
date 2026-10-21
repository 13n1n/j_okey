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
def rig(tmp_path):
    client = FakeMqtt()
    rt = RobotRuntime("rob-1", MAP, init_x=2.5, init_y=2.5, client=client,
                      state_file=tmp_path / "state.json")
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


def test_restart_resumes_program_from_last_pose(tmp_path):
    state_file = tmp_path / "s.json"
    rt_client = FakeMqtt()
    rt = RobotRuntime("rob-1", MAP, 2.5, 2.5, client=rt_client, state_file=state_file)
    rt.on_wire_program(Program(program_id="t9", serial_number="rob-1", parts=[
        Part(op="rotate", deg=90),          # n22 -> n12 is north: pivot first
        Part(op="move", meters=1.0, node="n12"),
        Part(op="grab", seconds=0.5),
    ]).model_dump_json(by_alias=True, exclude_none=True))
    for _ in range(int(0.3 / TICK)):  # stop mid-pivot
        rt.tick(TICK)
    last = [json.loads(p) for t, p in rt_client.published
            if t == "uagv/rob-1/state"][-1]  # checkpoint = last emitted state
    assert last["programId"] == "t9"

    rt2 = RobotRuntime("rob-1", MAP, 9.9, 9.9, client=FakeMqtt(),  # init pose ignored
                       state_file=state_file)
    resumed = json.loads(rt2.status_json())
    assert resumed["programId"] == "t9"  # same task
    assert resumed["agvPosition"] == last["agvPosition"]  # exact pose + rotation
    assert resumed["partIndex"] == last["partIndex"]
    for _ in range(int(10 / TICK)):
        rt2.tick(TICK)
    done = json.loads(rt2.status_json())
    assert done["programId"] == "" and done["lastNodeId"] == "n12"  # finished the job


def test_restart_resumes_idle_at_last_pose(tmp_path):
    state_file = tmp_path / "s.json"
    rt = RobotRuntime("rob-1", MAP, 2.5, 2.5, client=FakeMqtt(), state_file=state_file)
    rt.tick(TICK)  # idle tick still checkpoints the pose
    rt2 = RobotRuntime("rob-1", MAP, 9.9, 9.9, client=FakeMqtt(), state_file=state_file)
    s = json.loads(rt2.status_json())
    assert s["programId"] == ""
    assert (s["agvPosition"]["x"], s["agvPosition"]["y"]) == (2.5, 2.5)
