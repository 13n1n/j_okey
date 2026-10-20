"""RobotRuntime tests: wire-in / sim / state-out, no broker, no ROS."""
import json

import pytest

from robot_sim.runtime import RobotRuntime
from lib.models import MapGraph
from lib.vda5050 import NodePosition, Order, OrderEdge, OrderNode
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


def order_json():
    m = MapGraph.load(MAP)
    route = ["n22", "n23", "n24"]
    nodes = [OrderNode(node_id=r, sequence_id=i,
                       node_position=NodePosition(x=m.node(r).x, y=m.node(r).y))
             for i, r in enumerate(route)]
    edges = [OrderEdge(edge_id=f"{route[i]}-{route[i+1]}", sequence_id=i,
                       start_node_id=route[i], end_node_id=route[i + 1])
             for i in range(len(route) - 1)]
    return Order(order_id="t9", serial_number="rob-1", nodes=nodes, edges=edges)\
        .model_dump_json(by_alias=True, exclude_none=True)


def test_order_roundtrip_through_runtime(rig):
    rt, client = rig
    rt.on_wire_order(order_json())
    for _ in range(int(10 / TICK)):
        rt.tick(TICK)
    states = [json.loads(p) for t, p in client.published if t == "uagv/rob-1/state"]
    assert states, "no state ever published"
    assert states[-1]["orderId"] == ""  # order finished
    assert states[-1]["lastNodeId"] == "n24"


def test_malformed_payload_ignored(rig):
    rt, client = rig
    rt.on_wire_order('{"orderId": "x", "nodes": "garbage"}')
    rt.tick(TICK)
    states = [json.loads(p) for t, p in client.published]
    assert states and all(s["errors"] == [] for s in states)  # no crash, no error states


def test_status_json_shape(rig):
    rt, _ = rig
    st = json.loads(rt.status_json())
    assert st["serialNumber"] == "rob-1"
    assert st["lastNodeId"] == "n22"
    assert "agvPosition" in st


def test_initial_pose_snaps_to_nearest_node(rig):
    rt, _ = rig
    assert rt.agent.last_node_id == "n22"  # (2.5, 2.5) is node n22


def test_real_paho_client_constructible():
    rt = RobotRuntime("rob-2", MAP, 1.0, 1.0)  # creates real paho client, no connect
    assert rt._client is not None
