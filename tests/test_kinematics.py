import math

import pytest

from common.graph import WarehouseGraph
from robot_sim.logic import IDLE, MANUAL, MOVING, RETURNING, STUCK, RobotLogic


@pytest.fixture
def graph():
    return WarehouseGraph({
        "name": "tiny",
        "bounds": {"x0": 0, "y0": 0, "x1": 10, "y1": 10},
        "nodes": [
            {"id": "a", "x": 1.0, "y": 1.0, "type": "parking"},
            {"id": "b", "x": 5.0, "y": 1.0, "type": "path"},
            {"id": "c", "x": 5.0, "y": 5.0, "type": "target"},
        ],
        "edges": [["a", "b"], ["b", "c"]],
    })


def run(r, seconds, dt=0.01):
    for _ in range(int(seconds / dt)):
        r.tick(dt)


def test_order_drives_through_waypoints(graph):
    r = RobotLogic(graph, 1.0, 1.0)
    r.set_order("o1", 0, [{"nodeId": "b", "x": 5.0, "y": 1.0},
                          {"nodeId": "c", "x": 5.0, "y": 5.0}])
    assert r.state == MOVING
    run(r, 30)
    assert r.state == IDLE and r.order_id == ""
    assert math.hypot(r.x - 5.0, r.y - 5.0) < 0.1
    assert r.last_node_id == "c"


def test_rotation_is_capped_at_90deg_per_s(graph):
    r = RobotLogic(graph, 1.0, 1.0, theta=0.0)
    r.manual_drive("left", 0.5)
    r.tick(0.5)
    assert math.isclose(r.theta, math.pi / 4, abs_tol=1e-6)  # 90 deg/s * 0.5 s


def test_manual_quantum_and_mode(graph):
    r = RobotLogic(graph, 1.0, 1.0)
    r.manual_drive("forward", 0.5)
    assert r.state == MANUAL and r.operating_mode == "MANUAL"
    run(r, 1.0)
    assert math.isclose(r.x, 1.0 + 1.2 * 0.5, abs_tol=1e-6)
    assert r.state == IDLE


def test_manual_backward_offroad_then_resume_returns_to_edge(graph):
    r = RobotLogic(graph, 3.0, 1.0)  # on edge a-b
    r.manual_drive("left", 1.0)      # face +y (90 deg at 90 deg/s)
    run(r, 1.0)
    assert math.isclose(r.theta, math.pi / 2, abs_tol=1e-6)
    r.manual_drive("backward", 0.5)
    run(r, 1.0)
    assert r.y < 1.0 - 0.5  # offroad
    r.resume()
    assert r.state == RETURNING
    run(r, 10)
    assert r.state == IDLE
    assert r.y >= 1.0 - 0.3  # back on the edge line
    assert r.operating_mode == "AUTOMATIC"


def test_wall_collision_stops_and_reports(graph):
    r = RobotLogic(graph, 1.0, 0.8)
    r.manual_drive("backward", 2.0)
    run(r, 2.0)
    assert r.y >= graph.bounds["y0"]
    assert any(e["errorType"] == "wallCollision" for e in r.errors)
    assert r.state == IDLE


def test_stuck_ignores_orders_until_cleared(graph):
    r = RobotLogic(graph, 1.0, 1.0)
    r.inject_fault()
    assert r.state == STUCK
    r.set_order("o", 0, [{"nodeId": "b", "x": 5.0, "y": 1.0}])
    assert r.state == STUCK and not r.waypoints
    r.clear_fault()
    assert r.state == IDLE and r.errors == []
    r.set_order("o", 0, [{"nodeId": "b", "x": 5.0, "y": 1.0}])
    assert r.state == MOVING


def test_status_snapshot(graph):
    r = RobotLogic(graph, 1.0, 1.0)
    s = r.status()
    assert s["lastNodeId"] == "a" and s["operatingMode"] == "AUTOMATIC"
    assert s["state"] == IDLE
