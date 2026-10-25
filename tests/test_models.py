from types import SimpleNamespace

import math

import pytest
from pydantic import ValidationError

from lib.models import Edge, MapGraph, Node, PathNotFound
from lib.rpc import Part, Program, State

RAW = {
    "name": "tiny",
    "bounds": {"x0": -0.5, "y0": -0.5, "x1": 2.5, "y1": 1.5},
    "nodes": [{"id": "a", "x": 0.5, "y": 0.5}, {"id": "b", "x": 1.5, "y": 0.5}],
    "edges": [["a", "b"]],
}


@pytest.fixture
def map_graph() -> MapGraph:
    return MapGraph.load("map/normal.json")


def test_all_shipped_maps_load():
    for path in ("map/normal.json", "map/hardcore.json", "map/archive.json"):
        m = MapGraph.load(path)
        assert m.nodes and m.edges


def test_load_normal_map(map_graph):
    assert len(map_graph.nodes) == 31
    assert len(map_graph.edges) == 38
    assert map_graph.parking_ids() == ["n16", "n26", "n36"]
    assert all(isinstance(e.start, Node) and isinstance(e.end, Node)
               for e in map_graph.edges)


def test_unknown_node_raises(map_graph):
    with pytest.raises(KeyError):
        map_graph.node("nope")


def test_nodes_derived_from_edges(map_graph):
    endpoints = {nid for e in map_graph.edges for nid in (e.start.id, e.end.id)}
    assert {n.id for n in map_graph.nodes} == endpoints


def test_edge_length_is_metric(map_graph):
    for e in map_graph.edges:
        assert e.length == pytest.approx(1.0)  # unit grid in all shipped maps


def test_roundtrip_through_merged_format(map_graph):
    again = MapGraph.model_validate(map_graph.model_dump())
    assert {n.id for n in again.nodes} == {n.id for n in map_graph.nodes}
    assert len(again.edges) == len(map_graph.edges)


def test_rejects_unknown_edge_endpoint():
    bad = {**RAW, "edges": [["a", "ghost"]]}
    with pytest.raises(ValidationError, match="unknown node"):
        MapGraph.model_validate(bad)


def test_rejects_duplicate_node_id():
    bad = {**RAW, "nodes": RAW["nodes"] + [{"id": "a", "x": 9, "y": 9}]}
    with pytest.raises(ValidationError, match="duplicate node id"):
        MapGraph.model_validate(bad)


def test_rejects_orphan_node():
    bad = {**RAW, "nodes": RAW["nodes"] + [{"id": "lonely", "x": 2.5, "y": 0.5}]}
    with pytest.raises(ValidationError, match="not used by any edge"):
        MapGraph.model_validate(bad)


def test_accepts_edge_instances_directly():
    m = MapGraph(name="t", bounds=RAW["bounds"], edges=[
        Edge(start=Node(id="a", x=0.5, y=0.5), end=Node(id="b", x=1.5, y=0.5))])
    assert [n.id for n in m.nodes] == ["a", "b"]


def test_dijkstra_shortest(map_graph):
    path = map_graph.shortest_path("n00", "n04")
    assert path[0] == "n00" and path[-1] == "n04"
    # every hop must be a real edge
    adj = map_graph.neighbors()
    for a, b in zip(path, path[1:]):
        assert b in adj[a]


def test_dijkstra_symmetry_length(map_graph):
    assert len(map_graph.shortest_path("n00", "n36")) == \
        len(map_graph.shortest_path("n36", "n00"))


def test_dijkstra_unreachable_raises(map_graph):
    with pytest.raises(PathNotFound):
        map_graph.shortest_path("n00", "not-a-node")


def test_edge_cost_hook_detours(map_graph):
    expensive = lambda e: 100.0 if e.end.id == "n01" else e.length  # noqa: E731
    path = map_graph.shortest_path("n00", "n02", edge_cost=expensive)
    assert "n01" not in path


def _robot_with_route(map_graph: MapGraph, *nodes: str) -> None:
    """Fleet stub: a robot whose program drives through `nodes`, currently
    standing on the first of them."""
    map_graph.robots["r-busy"] = SimpleNamespace(
        serial="r-busy",
        program=Program(program_id="p1", serial_number="r-busy",
                        parts=[Part(op="move", meters=1.0, node=n) for n in nodes]),
        state=State(serial_number="r-busy",
                    last_node_id=nodes[0] if nodes else ""))


def test_busy_route_detours(map_graph):
    direct = map_graph.shortest_path("n22", "n24")
    assert direct == ["n22", "n23", "n24"]
    _robot_with_route(map_graph, "n23")
    detour = map_graph.shortest_path("n22", "n24")
    assert detour[0] == "n22" and detour[-1] == "n24"
    assert "n23" not in detour and len(detour) > len(direct)
    for a, b in zip(detour, detour[1:]):  # still a real path
        assert b in map_graph.neighbors()[a]


def test_busy_gateway_makes_route_infinite(map_graph):
    # n25 is the only gateway to the right arm of the map
    _robot_with_route(map_graph, "n25")
    with pytest.raises(PathNotFound):
        map_graph.shortest_path("n22", "n26")


def test_busy_goal_raises(map_graph):
    _robot_with_route(map_graph, "n22", "n23", "n24")
    with pytest.raises(PathNotFound):
        map_graph.shortest_path("n00", "n24")


def test_idle_robot_blocks_only_its_node(map_graph):
    map_graph.robots["r-idle"] = SimpleNamespace(
        serial="r-idle", program=None,
        state=State(serial_number="r-idle", last_node_id="n23"))
    detour = map_graph.shortest_path("n22", "n24")
    assert detour[0] == "n22" and detour[-1] == "n24"
    assert "n23" not in detour  # occupied node: paths must not pass through it


def test_empty_fleet_blocks_nothing(map_graph):
    assert map_graph.shortest_path("n22", "n24") == ["n22", "n23", "n24"]


def test_driven_tail_released_as_robot_advances(map_graph):
    # n22 -> n23 -> n24 -> n25, the robot already reached n24
    _robot_with_route(map_graph, "n23", "n24", "n25")
    map_graph.robots["r-busy"].state = State(
        serial_number="r-busy", last_node_id="n24")
    assert map_graph.shortest_path("n21", "n22")[-1] == "n22"  # n22, n23 freed
    assert "n23" not in map_graph.busy_nodes()
    assert map_graph.busy_nodes() >= {"n24", "n25"}  # ahead stays reserved


def test_own_reservation_ignored(map_graph):
    _robot_with_route(map_graph, "n23")  # the robot asking for the route
    path = map_graph.shortest_path("n22", "n24", exclude_serial="r-busy")
    assert path == ["n22", "n23", "n24"]


def test_stay_on_node_is_a_valid_path(map_graph):
    assert map_graph.shortest_path("n22", "n22") == ["n22"]


def test_path_not_found_carries_blockers(map_graph):
    _robot_with_route(map_graph, "n25")  # gateway held by one robot
    with pytest.raises(PathNotFound) as ei:
        map_graph.shortest_path("n22", "n26")
    assert [r.serial for r in ei.value.blockers] == ["r-busy"]


def test_path_not_found_carries_frontier_blockers_on_detours(map_graph):
    # a blocker on the direct route, another on the only detour: the
    # frontier sees both — give-way may clear either
    map_graph.robots["r-stuck"] = SimpleNamespace(
        serial="r-stuck", program=None,
        state=State(serial_number="r-stuck", last_node_id="n20"))
    map_graph.robots["r-aside"] = SimpleNamespace(
        serial="r-aside", program=None,
        state=State(serial_number="r-aside", last_node_id="n01"))
    with pytest.raises(PathNotFound) as ei:
        map_graph.shortest_path("n10", "n30")
    assert {r.serial for r in ei.value.blockers} == {"r-stuck", "r-aside"}


def test_path_not_found_without_physical_route_has_no_blockers(map_graph):
    with pytest.raises(PathNotFound) as ei:
        map_graph.shortest_path("n00", "not-a-node")
    assert ei.value.blockers == []


def _edge(a: tuple[float, float], b: tuple[float, float]) -> Edge:
    return Edge(start=Node(id="a", x=a[0], y=a[1]), end=Node(id="b", x=b[0], y=b[1]))


def test_traffic_cost_busy_infinite_length_otherwise():
    assert MapGraph.traffic_cost({"b"})(_edge((0.0, 0.0), (3.0, 4.0))) == math.inf
    assert MapGraph.traffic_cost(set())(_edge((0.0, 0.0), (3.0, 4.0))) == 5.0


def test_traffic_cost_away_discounts_distance():
    cost = MapGraph.traffic_cost_away((0.0, 0.0), set())
    near = cost(_edge((0.0, 0.0), (1.0, 0.0)))   # length 1, ends 1 m away
    far = cost(_edge((8.0, 0.0), (9.0, 0.0)))    # length 1, ends 9 m away
    assert 0.0 < far < near  # farther from the position = cheaper
    blocked = MapGraph.traffic_cost_away((0.0, 0.0), {"b"})
    assert blocked(_edge((0.0, 0.0), (1.0, 0.0))) == math.inf


# --- nearest_edge (offroad rejoin anchor) -----------------------------------
def test_nearest_edge_projects_orthogonally(map_graph):
    # the n22–n12 column edge runs at x=2.5: 0.4 m east of its middle
    e, (px, py), dist = map_graph.nearest_edge(2.9, 3.0)
    assert {e.start.id, e.end.id} == {"n22", "n12"}
    assert (px, py) == (2.5, 3.0)
    assert dist == pytest.approx(0.4)


def test_nearest_edge_clamps_to_segment_end():
    m = MapGraph.model_validate(RAW)  # one edge a(0.5,0.5)-b(1.5,0.5)
    e, (px, py), dist = m.nearest_edge(2.5, 1.5)  # diagonal beyond b
    assert (e.start.id, e.end.id) == ("a", "b")
    assert (px, py) == (1.5, 0.5)  # the endpoint, not the infinite line
    assert dist == pytest.approx(math.hypot(1.0, 1.0))


def test_nearest_edge_skips_blocked_edges(map_graph):
    blocked = map_graph.nearest_edge(2.9, 3.0, blocked_nodes={"n22", "n12"})
    assert blocked is not None
    e, (px, py), dist = blocked  # the n22–n23 row is second nearest (n23 free)
    assert {e.start.id, e.end.id} == {"n22", "n23"}
    assert (px, py) == (2.9, 2.5) and dist == pytest.approx(0.5)


def test_nearest_edge_none_when_everything_blocked(map_graph):
    every = {n.id for n in map_graph.nodes}
    assert map_graph.nearest_edge(2.9, 3.0, blocked_nodes=every) is None
