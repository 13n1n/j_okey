import math

import pytest

from common.graph import WarehouseGraph
from robot_sim.logic import (IDLE, MANUAL, MOVING, PAUSED, RETURNING, STUCK,
                             RobotLogic, LIN_SPEED, ROT_SPEED)


@pytest.fixture
def graph():
    return WarehouseGraph({
        "name": "tiny",
        "bounds": {"x0": -2, "y0": -2, "x1": 4, "y1": 4},
        "nodes": [
            {"id": "a", "x": 0.0, "y": 0.0, "type": "parking"},
            {"id": "b", "x": 1.0, "y": 0.0, "type": "path"},
            {"id": "c", "x": 1.0, "y": 1.0, "type": "target"},
        ],
        "edges": [["a", "b"], ["b", "c"]],
    })


def run(r, seconds, dt=0.001):
    events = []
    for _ in range(int(round(seconds / dt))):
        events.extend(r.tick(dt))
    return events


def types(events):
    return [e["type"] for e in events]


def test_go_forward_one_unit_takes_under_a_second(graph):
    r = RobotLogic(graph, 0.0, 0.0)
    r.set_order("o", 0, [{"op": "go", "dir": "forward", "units": 1, "node": "b"}])
    ev = run(r, 1.0)
    assert types(ev) == ["partDone", "orderDone"] and ev[0]["nodeId"] == "b"
    assert r.last_node_id == "b"
    assert math.isclose(r.x, 1.0) and math.isclose(r.y, 0.0)
    assert r.state == IDLE  # single-part program: done immediately


def test_turn_then_go_program_events(graph):
    r = RobotLogic(graph, 0.0, 0.0)
    r.set_order("o1", 0, [
        {"op": "go", "dir": "forward", "units": 1, "node": "b"},
        {"op": "turn", "deg": 90},
        {"op": "go", "dir": "forward", "units": 1, "node": "c"},
    ])
    assert r.state == MOVING
    ev = run(r, 5.0)
    done = [e for e in ev if e["type"] == "partDone"]
    assert [e["partIndex"] for e in done] == [0, 1, 2]
    assert done[1]["part"] == {"op": "turn", "deg": 90}
    assert types(ev)[-1] == "orderDone"
    assert r.state == IDLE and r.order_id == ""
    assert math.isclose(r.x, 1.0) and math.isclose(r.y, 1.0)
    assert r.last_node_id == "c"


def test_motion_speeds_match_contract(graph):
    # 1.5 units/s and 140 deg/s exactly
    r = RobotLogic(graph, 0.0, 0.0)
    r.set_order("o", 0, [{"op": "go", "dir": "forward", "units": 1, "node": "b"}])
    run(r, 0.5)
    assert math.isclose(r.x, LIN_SPEED * 0.5, abs_tol=1e-9)  # not finished yet
    r2 = RobotLogic(graph, 0.0, 0.0)
    r2.set_order("o", 0, [{"op": "turn", "deg": 90}])
    run(r2, 0.5)
    assert math.isclose(r2.theta, ROT_SPEED * 0.5, abs_tol=1e-6)


def test_wait_part_and_backward(graph):
    r = RobotLogic(graph, 1.0, 0.0)  # on b
    r.set_order("o", 0, [
        {"op": "wait", "seconds": 0.3},
        {"op": "turn", "deg": -90},   # face south
        {"op": "go", "dir": "backward", "units": 1, "node": "c"},  # north = c
    ])
    ev = run(r, 5.0)
    assert types(ev) == ["partDone", "partDone", "partDone", "orderDone"]
    assert math.isclose(r.x, 1.0) and math.isclose(r.y, 1.0)
    assert r.last_node_id == "c"
    assert math.isclose(r.theta % (2 * math.pi), math.radians(270), abs_tol=1e-6)


def test_pause_resume_keeps_program(graph):
    r = RobotLogic(graph, 0.0, 0.0)
    r.set_order("o", 0, [
        {"op": "go", "dir": "forward", "units": 1, "node": "b"},
        {"op": "wait", "seconds": 5.0},
    ])
    run(r, 0.2)
    r.pause_order()
    assert r.state == PAUSED and r.paused
    x_frozen = r.x
    run(r, 1.0)
    assert math.isclose(r.x, x_frozen)      # frozen mid-part
    assert r.part_index == 0 and r.order_id == "o"
    r.resume_order()
    assert r.state == MOVING and not r.paused
    run(r, 0.6)                             # finish the go
    assert r.part_index == 1
    run(r, 5.0)                             # wait part runs out
    assert r.state == IDLE  # program completed after resume


def test_stop_cancels_program(graph):
    r = RobotLogic(graph, 0.0, 0.0)
    r.set_order("o", 0, [{"op": "go", "dir": "forward", "units": 1, "node": "b"}])
    run(r, 0.2)
    r.stop()
    assert r.state == IDLE and r.program == [] and r.order_id == ""
    assert types(run(r, 1.0)) == []


def test_manual_quantum_and_mode(graph):
    r = RobotLogic(graph, 0.0, 0.0)
    r.manual_drive("forward", 0.5)
    assert r.state == MANUAL and r.operating_mode == "MANUAL"
    run(r, 1.0)
    assert math.isclose(r.x, 1.5 * 0.5, abs_tol=1e-6)
    assert r.state == IDLE


def test_manual_cancels_program(graph):
    r = RobotLogic(graph, 0.0, 0.0)
    r.set_order("o", 0, [{"op": "go", "dir": "forward", "units": 1, "node": "b"}])
    r.manual_drive("left", 0.1)
    assert r.program == [] and r.order_id == ""


def test_manual_backward_offroad_then_resume_returns_to_edge(graph):
    r = RobotLogic(graph, 0.5, 0.0)  # on edge a-b
    r.manual_drive("left", 90.0 / 140.0)  # face +y
    run(r, 1.0)
    assert math.isclose(r.theta, math.pi / 2, abs_tol=1e-6)
    r.manual_drive("backward", 0.5)
    run(r, 1.0)
    assert r.y < -0.5  # offroad
    r.resume()
    assert r.state == RETURNING
    run(r, 10)
    assert r.state == IDLE
    assert r.y >= -0.25  # back on the edge line
    assert r.operating_mode == "AUTOMATIC"


def test_wall_collision_stops_and_reports(graph):
    r = RobotLogic(graph, 0.0, 0.0)
    r.manual_drive("backward", 5.0)
    ev = run(r, 2.0)
    assert r.y >= graph.bounds["y0"]
    assert any(e["type"] == "wallStop" for e in ev)
    assert any(e["errorType"] == "wallCollision" for e in r.errors)
    assert r.state == IDLE


def test_wall_collision_during_program_drops_it(graph):
    r = RobotLogic(graph, 0.0, 0.0, theta=math.pi)  # facing -x, wall behind a
    r.set_order("o", 0, [{"op": "go", "dir": "forward", "units": 5, "node": ""}])
    ev = run(r, 2.0)
    assert any(e["type"] == "wallStop" for e in ev)
    assert r.state == IDLE and r.program == []


def test_stuck_ignores_orders_until_cleared(graph):
    r = RobotLogic(graph, 0.0, 0.0)
    r.inject_fault()
    assert r.state == STUCK
    r.set_order("o", 0, [{"op": "go", "dir": "forward", "units": 1, "node": "b"}])
    assert r.state == STUCK and not r.program
    r.clear_fault()
    assert r.state == IDLE and r.errors == []
    r.set_order("o", 0, [{"op": "go", "dir": "forward", "units": 1, "node": "b"}])
    assert r.state == MOVING


def test_status_snapshot(graph):
    r = RobotLogic(graph, 0.0, 0.0)
    r.set_order("o", 0, [
        {"op": "go", "dir": "forward", "units": 1, "node": "b"},
        {"op": "go", "dir": "forward", "units": 1, "node": "c"},
    ])
    s = r.status()
    assert s["lastNodeId"] == "a" and s["operatingMode"] == "AUTOMATIC"
    assert s["state"] == MOVING and s["partIndex"] == 0
    assert s["programParts"] == 2 and s["paused"] is False
    assert s["targetNodeId"] == "b"
