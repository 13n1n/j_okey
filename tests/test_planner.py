import math

import pytest

from common.graph import WarehouseGraph
from orchestrator.planner import (GO_T, TURN_T, HORIZON, TimeTable,
                                  commit_plan, heading_from_theta,
                                  plan_program, standing)


@pytest.fixture
def grid():
    """Line grid, edge = 1 unit, plus a north/south stem at c:
    e(1,0) - c(2,0) - w(3,0) - x(4,0)
              |
             n(2,1)   s(2,-1)"""
    return WarehouseGraph({
        "name": "line",
        "bounds": {"x0": 0, "y0": -2, "x1": 5, "y1": 2},
        "nodes": [
            {"id": "e", "x": 1.0, "y": 0.0, "type": "path"},
            {"id": "c", "x": 2.0, "y": 0.0, "type": "path"},
            {"id": "w", "x": 3.0, "y": 0.0, "type": "path"},
            {"id": "x", "x": 4.0, "y": 0.0, "type": "path"},
            {"id": "n", "x": 2.0, "y": 1.0, "type": "path"},
            {"id": "s", "x": 2.0, "y": -1.0, "type": "path"},
        ],
        "edges": [["e", "c"], ["c", "w"], ["w", "x"], ["c", "n"], ["c", "s"]],
    })


def assert_no_cross_owner_overlap(table: TimeTable):
    for space in (table.nodes, table.edges):
        for intervals in space.values():
            for i, a in enumerate(intervals):
                for b in intervals[i + 1:]:
                    if a["owner"] != b["owner"]:
                        assert a["t1"] <= b["t0"] or b["t1"] <= a["t0"], (a, b)


def test_contract_speeds():
    assert math.isclose(GO_T, 1 / 1.5)
    assert GO_T < 1.0            # adjacent node in < 1 s
    assert math.isclose(TURN_T, 90 / 140)


def test_heading_helpers():
    assert heading_from_theta(0.0) == 0
    assert heading_from_theta(math.pi / 2) == 1
    assert heading_from_theta(math.pi) == 2
    assert heading_from_theta(-math.pi / 2) == 3
    assert heading_from_theta(3 * math.pi / 2 + 0.1) == 3  # mid-turn rounds to target


def test_straight_program_is_turn_then_gos(grid):
    t = TimeTable()
    plan = plan_program(grid, "e", "w", 0, t, "A", 100.0)
    assert plan is not None
    assert plan["nodes"] == ["e", "c", "w"]
    ops = [p["op"] for p in plan["program"]]
    assert ops == ["go", "go"]  # already facing east: no turns
    assert math.isclose(plan["rel"][-1][1], 2 * GO_T, abs_tol=1e-9)


def test_program_uses_only_allowed_primitives(grid):
    t = TimeTable()
    plan = plan_program(grid, "e", "n", 0, t, "A", 100.0)
    assert plan is not None
    for p in plan["program"]:
        if p["op"] == "turn":
            assert abs(p["deg"]) == 90
        elif p["op"] == "go":
            assert p["dir"] == "forward" and p["units"] == 1
        else:
            assert p["op"] == "wait" and p["seconds"] > 0
    turns = [p for p in plan["program"] if p["op"] == "turn"]
    assert len(turns) == 1 and turns[0]["deg"] == 90  # at c: east -> north
    # go e->c, turn +90 at c, go c->n
    assert math.isclose(plan["rel"][-1][1], 2 * GO_T + TURN_T, abs_tol=1e-9)


def test_crossing_robot_schedules_a_wait(grid):
    # A crosses c eastbound; B comes from the north at the same time
    t = TimeTable()
    a = plan_program(grid, "e", "w", 0, t, "A", 100.0)
    commit_plan(t, "A", a["nodes"], a["program"], 100.0)
    b = plan_program(grid, "n", "s", 3, t, "B", 100.0)
    assert b is not None
    # B cannot enter c while A holds it: the plan must start with a wait
    assert b["program"][0]["op"] == "wait" and b["program"][0]["seconds"] > 0
    commit_plan(t, "B", b["nodes"], b["program"], 100.0)
    assert_no_cross_owner_overlap(t)


def test_opposing_robots_serialize_on_shared_corridor(grid):
    """A drives e->x through the corridor; B follows from the stem to w
    and must wait for A's transit windows before entering c and w."""
    t = TimeTable()
    a = plan_program(grid, "e", "x", 0, t, "A", 100.0)
    commit_plan(t, "A", a["nodes"], a["program"], 100.0)
    b = plan_program(grid, "n", "w", 3, t, "B", 100.0)
    assert b is not None
    assert b["program"][0]["op"] == "wait"  # let A cross the stem junction
    commit_plan(t, "B", b["nodes"], b["program"], 100.0)
    assert_no_cross_owner_overlap(t)


def test_arrived_robot_blocks_its_goal_until_it_departs(grid):
    """A's goal hold is rolling: nobody may plan to the same goal node
    behind the nominal hold - standing is forever until departure."""
    t = TimeTable()
    a = plan_program(grid, "e", "w", 0, t, "A", 100.0)
    commit_plan(t, "A", a["nodes"], a["program"], 100.0)
    # C wants the same goal: threading after A's 2 s hold is a bet on A
    # leaving - the planner must refuse (rolling block)
    c = plan_program(grid, "e", "w", 0, t, "C", 100.0)
    assert c is None
    # ...and through-traffic over A's standing goal is blocked too
    assert plan_program(grid, "e", "x", 0, t, "D", 100.0) is None
    # (the stem junction c itself frees once A transited it: not blocked)
    assert plan_program(grid, "n", "s", 3, t, "E", 100.0) is not None
    # the moment A departs, everything frees up
    t.drop_owner("A")
    assert plan_program(grid, "e", "w", 0, t, "C", 100.0) is not None


def test_tail_release_frees_the_crossing(grid):
    # A long gone: its tail must not block B any longer
    t = TimeTable()
    a = plan_program(grid, "e", "w", 0, t, "A", 100.0)
    commit_plan(t, "A", a["nodes"], a["program"], 100.0)
    t.expire(100.0 + a["rel"][-1][1] + 3.0)  # past A's arrival + goal hold
    b = plan_program(grid, "n", "s", 3, t, "B", 200.0)
    assert b is not None
    assert not [p for p in b["program"] if p["op"] == "wait"]


def test_permanently_blocked_goal_returns_none(grid):
    t = TimeTable()
    t.add_node("w", "X", 0.0, 1000.0)  # someone parks on the goal
    assert plan_program(grid, "e", "w", 0, t, "A", 10.0) is None


def test_horizon_caps_wait_loops(grid):
    t = TimeTable()
    t.add_node("c", "X", 0.0, HORIZON + 50.0)  # crossing blocked past horizon
    assert plan_program(grid, "e", "w", 0, t, "A", 10.0) is None


def test_start_equals_goal_is_free(grid):
    t = TimeTable()
    plan = plan_program(grid, "c", "c", 0, t, "A", 42.0)
    assert plan["nodes"] == ["c"] and plan["program"] == []


def test_timetable_owner_isolation_and_drop(grid):
    t = TimeTable()
    t.add_node("c", "A", 0.0, 10.0)
    assert t.node_free("c", "A", 5.0, 6.0)       # own interval is fine
    assert not t.node_free("c", "B", 5.0, 6.0)   # others blocked
    assert t.node_free("c", "B", 10.0, 12.0)     # after release
    assert not t.node_free("c", "B", 9.9, 10.1)  # overlapping counts
    t.add_node("c", "B", 20.0, 30.0)
    assert t.overlaps_others("A") is False
    t.add_node("c", "A", 25.0, 26.0)
    assert t.overlaps_others("A") is True
    t.drop_owner("A")
    assert t.node_free("c", "B", 25.0, 26.0)


def test_drop_owner_from_releases_only_the_future(grid):
    t = TimeTable()
    t.add_node("c", "A", 0.0, 5.0)    # executed tail
    t.add_node("c", "A", 10.0, 20.0)  # remaining schedule
    t.drop_owner_from("A", 8.0)
    assert t.node_free("c", "B", 10.0, 15.0)   # future is gone...
    assert not t.node_free("c", "B", 1.0, 2.0)  # ...but the past tail lingers
    t.expire(6.0)  # until it ages out - a carried tail never blocks anyone
    assert t.node_free("c", "B", 1.0, 2.0)


def test_commit_plan_covers_waits_turns_and_goal_hold(grid):
    t = TimeTable()
    prog = [
        {"op": "wait", "seconds": 1.0},
        {"op": "go", "dir": "forward", "units": 1, "node": "c"},
        {"op": "turn", "deg": 90},
        {"op": "go", "dir": "forward", "units": 1, "node": "n"},
    ]
    commit_plan(t, "A", ["e", "c", "n"], prog, 50.0)
    e_iv = [iv for iv in t.nodes["e"] if iv["owner"] == "A"]
    assert any(math.isclose(iv["t0"], 50.0) for iv in e_iv)
    n_iv = [iv for iv in t.nodes["n"] if iv["owner"] == "A"]
    assert n_iv and n_iv[-1]["t1"] > n_iv[-1]["t0"]


def test_standing_rolling_claim(grid):
    t = TimeTable()
    standing(t, "c", "B", 100.0)
    assert not t.node_free("c", "A", 102.0, 103.0)
    # rolling: an active standing claim blocks even far-future plans -
    # no betting on the TTL seam; it only frees when it lapses (robot gone)
    assert not t.node_free("c", "A", 300.0, 301.0)
    t.expire(105.1)  # claim lapsed: robot died without renewing
    assert t.node_free("c", "A", 105.2, 106.0)
