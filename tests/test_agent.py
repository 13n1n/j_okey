import math

import pytest

from lib.agent import SAY_TTL, RobotAgent
from lib.models import MapGraph
from lib.rpc import Control, Part, Program, State
from lib.world import TICK, Body, PhysicalWorld

MAP = MapGraph.load("map/normal.json")


@pytest.fixture
def rig():
    world = PhysicalWorld(MAP.bounds)
    states = []
    node = MAP.node("n22")
    body = world.add_body(Body(node.x, node.y))

    def sink(st):
        states.append(st)
        if st.gated:  # test dispatcher: confirm every held node instantly
            agent.on_confirm(st.last_node_id)

    agent = RobotAgent("rob", body, MAP, sink)
    agent.set_last_known_node("n22")
    return world, agent, states


def _agent_at(node_id: str, sink) -> tuple[PhysicalWorld, RobotAgent]:
    """A robot with a plain recording sink: no automatic confirm."""
    world = PhysicalWorld(MAP.bounds)
    node = MAP.node(node_id)
    body = world.add_body(Body(node.x, node.y))
    agent = RobotAgent("rob", body, MAP, sink)
    agent.set_last_known_node(node_id)
    return world, agent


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
    world, agent, states = rig
    for _ in range(int(round(seconds / TICK))):
        world.step(TICK)
        agent.tick(TICK)


def test_state_emission_at_least_15hz(rig):
    world, agent, states = rig
    run(rig, 2.0)
    assert len(states) >= 30  # telemetry requirement: >= 15 states / second


def test_robot_gates_at_nodes_until_confirmed():
    states = []
    world, agent = _agent_at("n22", states.append)
    agent.receive_program("rob", program_to(["n22", "n23", "n24"]))
    assert states[-1].gated  # gated on the start node at acceptance
    for _ in range(int(1.0 / TICK)):  # no confirm: never departs
        world.step(TICK)
        agent.tick(TICK)
    assert math.hypot(agent.body.x - MAP.node("n22").x,
                      agent.body.y - MAP.node("n22").y) < 0.01

    agent.on_confirm("n22")
    for _ in range(int(3.0 / TICK)):  # one hop east
        world.step(TICK)
        agent.tick(TICK)
    assert agent.last_node_id == "n23"
    st = agent.build_state()
    assert st.gated  # gated again on arrival
    assert agent.checkpoint()["gate"] == "n23"  # survives a restart

    agent.on_confirm("wrong-node")
    assert agent.build_state().gated  # stale confirm ignored
    agent.on_confirm("n23")
    for _ in range(int(6.0 / TICK)):
        world.step(TICK)
        agent.tick(TICK)
    assert agent.last_node_id == "n24"
    assert agent.status() == "idle" and not agent.build_state().gated


def test_gated_robot_may_still_rotate():
    states = []
    world, agent = _agent_at("n22", states.append)
    agent.receive_program("rob", program_to(["n22", "n12"]))  # north: +90 deg
    for _ in range(int(0.8 / TICK)):  # 90 deg needs 0.56 s
        world.step(TICK)
        agent.tick(TICK)
    assert math.isclose(agent.body.heading, math.pi / 2, abs_tol=0.01)  # prepared
    assert agent.body.speed == 0.0  # ...but held at the node


def test_drives_route_and_finishes(rig):
    world, agent, states = rig
    agent.receive_program("rob", program_to(["n22", "n23", "n24"]))
    run(rig, 12.0)
    assert agent.last_node_id == "n24"
    assert states[-1].program_id == ""  # program released
    pos = states[-1].agv_position
    n = MAP.node("n24")
    assert math.hypot(pos.x - n.x, pos.y - n.y) < 0.01


def test_rotate_part_pivots_before_move(rig):
    world, agent, states = rig
    body = world.bodies[0]
    agent.receive_program("rob", program_to(["n22", "n12"]))  # north: +90 deg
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
    world, agent, states = rig
    for op in ("wait", "grab", "drop"):
        states.clear()
        agent.receive_program("rob", program_to(["n22", "n23"], dwell=Part(op=op, seconds=0.5)))
        run(rig, 8.0)
        waits = [s for s in states if s.waiting]
        assert waits, f"{op} never showed waiting state"
        assert states[-1].program_id == ""
        assert agent.last_node_id == "n23"


def test_empty_program_cancels(rig):
    world, agent, states = rig
    agent.receive_program("rob", program_to(["n22", "n23"]))
    run(rig, 0.5)
    assert agent.status() == "moving"
    agent.receive_program("rob", Program(program_id="", serial_number="rob"))
    run(rig, 0.1)
    assert agent.status() == "idle"


def test_180_turn_pivots_no_reverse(rig):
    world, agent, states = rig
    body = world.bodies[0]
    agent.receive_program("rob", program_to(["n22", "n21"]))  # dead behind
    min_x = body.x
    for _ in range(int(8 / TICK)):
        world.step(TICK)
        agent.tick(TICK)
        min_x = min(min_x, body.x)  # never drives east/backward
    assert agent.last_node_id == "n21"
    assert body.v >= -1e-9


def test_wall_grind_raises_error(rig):
    world, agent, states = rig
    body = world.bodies[0]
    body.x = MAP.bounds.x1 - body.radius - 0.05  # hugging the east wall
    agent.receive_program("rob", Program(program_id="p9", serial_number="rob", parts=[
        Part(op="move", meters=3.0, node=None)]))  # blind move into the wall
    run(rig, 2.0)
    assert any(e.error_type == "wallCollision" for e in states[-1].errors)
    assert agent.status() == "error"


def test_unknown_node_part_skipped(rig):
    world, agent, states = rig
    agent.receive_program("rob", Program(program_id="p8", serial_number="rob", parts=[
        Part(op="move", meters=1.0, node="nope"),
        Part(op="move", meters=1.0, node="n23")]))
    run(rig, 8.0)
    assert agent.last_node_id == "n23"


# --- manual (WASD) control -------------------------------------------------
def _manual(sink):
    world, agent = _agent_at("n22", sink)
    agent.receive_control(Control(manual=True))
    return world, agent


def _advance(world, agent, seconds):
    for _ in range(int(round(seconds / TICK))):
        world.step(TICK)
        agent.tick(TICK)


def test_take_control_clears_program_and_reports_control(rig):
    world, agent, states = rig
    agent.receive_program("rob", program_to(["n22", "n23"]))
    run(rig, 0.2)
    assert agent.status() == "moving"
    agent.receive_control(Control(manual=True))
    st = agent.build_state()
    assert st.program_id == "" and st.manual
    assert agent.status() == "control"
    assert agent.checkpoint()["manual"] is True  # survives a restart


def test_manual_drives_forward_and_backward():
    states = []
    world, agent = _manual(states.append)
    x0 = agent.body.x
    agent.receive_control(Control(move=1))
    _advance(world, agent, 1.0)
    assert agent.body.x == pytest.approx(x0 + 1.5, abs=0.06)  # SPEED forward
    agent.receive_control(Control(move=-1))
    _advance(world, agent, 0.5)
    assert agent.body.v < 0 and agent.body.x < x0 + 1.5  # backward
    agent.receive_control(Control(move=0))
    _advance(world, agent, 0.1)
    assert agent.body.speed == 0.0


def test_manual_turn_one_press_is_at_least_five_degrees():
    states = []
    world, agent = _manual(states.append)
    h0 = agent.body.heading
    agent.receive_control(Control(turn=5))  # one key press = one step
    _advance(world, agent, 0.2)  # a 5 deg pivot needs ~31 ms
    assert math.isclose(agent.body.heading, h0 + math.radians(5), abs_tol=0.01)


def test_manual_turn_cadence_is_90deg_per_second():
    states = []
    world, agent = _manual(states.append)
    h0 = agent.body.heading
    for _ in range(9):  # the UI sends one 5 deg step every 5/90 s
        agent.receive_control(Control(turn=5))
        _advance(world, agent, 5.0 / 90.0)
    assert math.isclose(agent.body.heading, h0 + math.radians(45), abs_tol=0.03)


def test_manual_turn_and_drive_combine():
    states = []
    world, agent = _manual(states.append)
    agent.receive_control(Control(move=1))
    agent.receive_control(Control(turn=-5))  # right
    _advance(world, agent, 0.2)
    assert agent.body.v > 0 and agent.body.heading != pytest.approx(0.0, abs=0.01)


def test_programs_ignored_while_manual():
    states = []
    world, agent = _manual(states.append)
    agent.receive_program("rob", program_to(["n22", "n23"]))
    _advance(world, agent, 0.5)
    assert agent.status() == "control"
    assert agent.body.speed == 0.0  # never started the program
    agent.receive_control(Control(manual=False))  # release: back in the fleet
    assert agent.status() == "idle"
    agent.receive_program("rob", program_to(["n22", "n23"]))
    assert agent.build_state().program_id == "p1"


def test_manual_drive_occupies_nearest_node():
    states = []
    world, agent = _manual(states.append)
    agent.receive_control(Control(move=1))  # east, straight through n23
    _advance(world, agent, 0.8)  # ~1.2 m: past n23 (1.0 m), short of n24
    assert agent.last_node_id == "n23"


# --- say (QoS 0 speech bubble) ----------------------------------------------
def test_say_shows_and_fades():
    states = []
    world, agent = _agent_at("n22", states.append)
    agent.receive_say("hello fleet")
    assert agent.build_state().saying == "hello fleet"
    run((world, agent, states), SAY_TTL + 0.2)
    assert agent.build_state().saying is None  # bubble expired


def test_say_rides_telemetry():
    states = []
    world, agent = _agent_at("n22", states.append)
    agent.receive_say("over the wire")
    assert states and states[-1].saying == "over the wire"
