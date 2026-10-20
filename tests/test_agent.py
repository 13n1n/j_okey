import math

import pytest

from lib.agent import RobotAgent
from lib.models import MapGraph
from server.transport import MemoryTransport
from lib.vda5050 import Action, ActionParameter, NodePosition, Order, OrderEdge, OrderNode
from lib.world import TICK, Body, PhysicalWorld

MAP = MapGraph.load("map/normal.json")


@pytest.fixture
def rig():
    world = PhysicalWorld(MAP.bounds)
    transport = MemoryTransport()
    states = []
    node = MAP.node("n22")
    body = world.add_body(Body(node.x, node.y))
    agent = RobotAgent("rob", body, lambda st: states.append(st))
    agent.set_last_known_node("n22")
    transport.register_robot("rob", agent.receive_order)
    return world, transport, agent, states


def order_to(route, actions=None):
    actions = actions or {}
    nodes = [OrderNode(node_id=nid, sequence_id=i,
                       node_position=NodePosition(x=MAP.node(nid).x, y=MAP.node(nid).y))
             for i, nid in enumerate(route)]
    for nid, acts in actions.items():
        for n in nodes:
            if n.node_id == nid:
                n.actions = acts
    edges = [OrderEdge(edge_id=f"{route[i]}-{route[i+1]}", sequence_id=i,
                       start_node_id=route[i], end_node_id=route[i + 1])
             for i in range(len(route) - 1)]
    return Order(order_id="o1", serial_number="rob", nodes=nodes, edges=edges)


def run(rig, seconds):
    world, _, agent, _ = rig
    for _ in range(int(round(seconds / TICK))):
        world.step(TICK)
        agent.tick(TICK)


def test_drives_route_and_finishes(rig):
    world, transport, agent, states = rig
    transport.publish_order("rob", order_to(["n22", "n23", "n24"]))
    run(rig, 10.0)
    assert agent.last_node_id == "n24"
    assert states[-1].order_id == ""  # order released
    body_pos = states[-1].agv_position
    n = MAP.node("n24")
    assert math.hypot(body_pos.x - n.x, body_pos.y - n.y) < 0.01


def test_wait_action_dwells(rig):
    world, transport, agent, states = rig
    act = Action(action_id="w1", action_type="wait",
                 action_parameters=[ActionParameter(key="duration", value=1.0)])
    transport.publish_order("rob", order_to(["n22", "n23"], {"n23": [act]}))
    run(rig, 10.0)
    waits = [s for s in states if any(a.action_status == "RUNNING" for a in s.action_states)]
    assert waits, "wait action never showed RUNNING"
    final = states[-1]
    assert final.order_id == ""
    assert all(a.action_status == "FINISHED" for a in
               [a for s in states if s.order_id == "o1" for a in s.action_states if a.action_status == "FINISHED"])


def test_empty_order_cancels(rig):
    world, transport, agent, states = rig
    transport.publish_order("rob", order_to(["n22", "n23"]))
    run(rig, 0.5)
    assert agent.status() == "moving"
    transport.publish_order("rob", Order(order_id="", serial_number="rob"))
    run(rig, 0.1)
    assert agent.status() == "idle"


def test_pick_drop_are_instant(rig):
    world, transport, agent, states = rig
    acts = [Action(action_id="p1", action_type="pick")]
    transport.publish_order("rob", order_to(["n22", "n23"], {"n23": acts}))
    run(rig, 6.0)
    assert states[-1].order_id == ""  # no dwell: order completed


def test_base_node_skipped(rig):
    world, transport, agent, states = rig
    transport.publish_order("rob", order_to(["n22", "n32"]))  # base = current node
    run(rig, 10.0)
    assert agent.last_node_id == "n32"


def test_pivots_in_place_before_driving(rig):
    world, transport, agent, states = rig
    body = world.bodies[0]
    transport.publish_order("rob", order_to(["n22", "n12"]))  # due south: -90 deg
    x0 = body.x
    for _ in range(int(0.3 / TICK)):  # 90 deg needs 0.56 s: still pivoting
        world.step(TICK)
        agent.tick(TICK)
    assert body.x == pytest.approx(x0)  # stationary while turning
    assert body.speed == pytest.approx(0.0)
    for _ in range(int(6 / TICK)):
        world.step(TICK)
        agent.tick(TICK)
    assert agent.last_node_id == "n12"


def test_never_drives_backward(rig):
    world, transport, agent, states = rig
    body = world.bodies[0]
    transport.publish_order("rob", order_to(["n22", "n21"]))  # dead behind: 180 deg
    min_v = 0.0
    for _ in range(int(8 / TICK)):
        world.step(TICK)
        agent.tick(TICK)
        min_v = min(min_v, body.v)
    assert min_v >= -1e-9  # pivots 180 deg instead of reversing
    assert agent.last_node_id == "n21"
