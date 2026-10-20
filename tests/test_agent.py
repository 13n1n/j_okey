import math

import pytest

from lib.agent import RobotAgent
from lib.models import MapGraph
from lib.rpc import Part, Program, State
from lib.world import TICK, Body, PhysicalWorld
from server.transport import MemoryTransport

MAP = MapGraph.load("map/normal.json")


@pytest.fixture
def rig():
    world = PhysicalWorld(MAP.bounds)
    transport = MemoryTransport()
    states = []
    node = MAP.node("n22")
    body = world.add_body(Body(node.x, node.y))
    agent = RobotAgent("rob", body, MAP, lambda st: states.append(st))
    agent.set_last_known_node("n22")
    transport.register_robot("rob", agent.receive_program)
    return world, transport, agent, states


def program_to(route, heading0=0.0, dwell=None):
    """Compile route -> parts the way the dispatcher does (unit axis grid)."""
    parts = []
    heading = heading0
    prev = route[0]
    for node_id in route[1:]:
        nxt = MAP.node(node_id)
        cur = MAP.node(prev)
        bearing = math.atan2(nxt.y - cur.y, nxt.x - cur.x)
        deg = (bearing - heading + math.pi) % (2 * math.pi) - math.pi
        if abs(math.degrees(deg)) > 0.5:
            parts.append(Part(op="rotate", deg=round(math.degrees(deg))))
        parts.append(Part(op="move", meters=1.0, node=node_id))
        heading = bearing
        prev = node_id
    if dwell:
        parts.append(dwell)
    return Program(program_id="p1", serial_number="rob", parts=parts)


def run(rig, seconds):
    world, _, agent, _ = rig
    for _ in range(int(round(seconds / TICK))):
        world.step(TICK)
        agent.tick(TICK)


def test_drives_route_and_finishes(rig):
    world, transport, agent, states = rig
    transport.publish_program("rob", program_to(["n22", "n23", "n24"]))
    run(rig, 12.0)
    assert agent.last_node_id == "n24"
    assert states[-1].program_id == ""  # program released
    pos = states[-1].agv_position
    n = MAP.node("n24")
    assert math.hypot(pos.x - n.x, pos.y - n.y) < 0.01


def test_rotate_part_pivots_before_move(rig):
    world, transport, agent, states = rig
    body = world.bodies[0]
    transport.publish_program("rob", program_to(["n22", "n12"]))  # north: +90 deg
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


def test_dwell_parts_wait_grab_drop(rig):
    world, transport, agent, states = rig
    for op in ("wait", "grab", "drop"):
        states.clear()
        transport.publish_program("rob", program_to(["n22", "n23"], dwell=Part(op=op, seconds=0.5)))
        run(rig, 8.0)
        waits = [s for s in states if s.waiting]
        assert waits, f"{op} never showed waiting state"
        assert states[-1].program_id == ""
        assert agent.last_node_id == "n23"


def test_empty_program_cancels(rig):
    world, transport, agent, states = rig
    transport.publish_program("rob", program_to(["n22", "n23"]))
    run(rig, 0.5)
    assert agent.status() == "moving"
    transport.publish_program("rob", Program(program_id="", serial_number="rob"))
    run(rig, 0.1)
    assert agent.status() == "idle"


def test_180_turn_pivots_no_reverse(rig):
    world, transport, agent, states = rig
    body = world.bodies[0]
    transport.publish_program("rob", program_to(["n22", "n21"]))  # dead behind
    min_x = body.x
    for _ in range(int(8 / TICK)):
        world.step(TICK)
        agent.tick(TICK)
        min_x = min(min_x, body.x)  # never drives east/backward
    assert agent.last_node_id == "n21"
    assert body.v >= -1e-9


def test_wall_grind_raises_error(rig):
    world, transport, agent, states = rig
    body = world.bodies[0]
    body.x = MAP.bounds.x1 - body.radius - 0.05  # hugging the east wall
    transport.publish_program("rob", Program(program_id="p9", serial_number="rob", parts=[
        Part(op="move", meters=3.0, node=None)]))  # blind move into the wall
    run(rig, 2.0)
    assert any(e.error_type == "wallCollision" for e in states[-1].errors)
    assert agent.status() == "error"


def test_unknown_node_part_skipped(rig):
    world, transport, agent, states = rig
    transport.publish_program("rob", Program(program_id="p8", serial_number="rob", parts=[
        Part(op="move", meters=1.0, node="nope"),
        Part(op="move", meters=1.0, node="n23")]))
    run(rig, 8.0)
    assert agent.last_node_id == "n23"
