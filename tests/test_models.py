from types import SimpleNamespace

import pytest
from pydantic import ValidationError

from lib.models import Edge, MapGraph, Node, PathNotFound
from lib.rpc import Part, Program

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
    # map/archive.json is a stale pre-strict-Literal artifact, never loadable
    for path in ("map/normal.json", "map/hardcore.json"):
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
    """Fleet stub: a robot whose program drives through `nodes`."""
    map_graph.robots["r-busy"] = SimpleNamespace(program=Program(
        program_id="p1", serial_number="r-busy",
        parts=[Part(op="move", meters=1.0, node=n) for n in nodes]))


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


def test_idle_robots_and_empty_fleet_block_nothing(map_graph):
    map_graph.robots["r-idle"] = SimpleNamespace(program=None)
    assert map_graph.shortest_path("n22", "n24") == ["n22", "n23", "n24"]
