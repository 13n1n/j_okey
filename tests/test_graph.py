import math

import pytest

from common.graph import WarehouseGraph, orthogonal_return_path


@pytest.fixture(scope="module")
def normal():
    return WarehouseGraph.load("map/normal.json")


@pytest.fixture(scope="module")
def hardcore():
    return WarehouseGraph.load("map/hardcore.json")


def test_maps_load(normal, hardcore):
    assert len(normal.nodes) == 31 and len(normal.edges) == 38
    assert len(hardcore.nodes) == 20 and len(hardcore.edges) == 20
    for g in (normal, hardcore):
        for a, b in g.edges:
            assert a in g.nodes and b in g.nodes
            assert b in g.adj[a] and a in g.adj[b]
        assert g.parking_nodes()


def test_all_nodes_reachable(normal, hardcore):
    for g in (normal, hardcore):
        ids = list(g.nodes)
        assert len(g.distances(ids[0])) == len(ids)


def test_bfs_is_shortest_and_blocked_edges_force_detour(normal):
    p = normal.bfs_path("n16", "n00")
    assert p[0] == "n16" and p[-1] == "n00"
    assert len(p) - 1 == normal.distances("n16")["n00"]
    direct = normal.bfs_path("n00", "n02")
    blocked = normal.bfs_path("n00", "n02",
                             blocked_edges={frozenset(("n00", "n01"))})
    assert blocked is not None and len(blocked) > len(direct)
    assert frozenset(("n00", "n01")) not in {frozenset((a, b)) for a, b in zip(blocked, blocked[1:])}
    assert normal.bfs_path("n00", "n00") == ["n00"]


def test_bfs_unreachable_with_blocked_nodes(hardcore):
    # left block only reaches the right column through n24/n25
    assert hardcore.bfs_path("n10", "n05") is not None
    assert hardcore.bfs_path("n10", "n05", blocked_nodes={"n24"}) is None


def test_cut_vertices(normal, hardcore):
    assert normal.cut_vertices() == {"n15", "n24", "n25", "n35"}
    assert hardcore.cut_vertices() == {"n05", "n15", "n24", "n25", "n35", "n45"}


def test_nearest_node_and_edge_point(normal):
    assert normal.nearest_node(1.4, 9.2) == "n00"
    a, b, px, py = normal.nearest_edge_point(3.0, 3.0)
    assert (a, b) in {(f"n{i}{j}", f"n{i+1}{j}") for i in range(4) for j in range(5)} | \
           {(f"n{i}{j}", f"n{i}{j+1}") for i in range(5) for j in range(4)}
    assert math.isclose(px, 3.0) and math.isclose(py, 3.0, abs_tol=0.5)


def test_nearest_edge_projection_on_diagonal(normal):
    _, _, px, py = normal.nearest_edge_point(2.4, 1.4)
    # must snap onto either horizontal y=1 or vertical x=1/3/5... within tolerance
    on_axis = math.isclose(py, 1.0) or math.isclose(px % 2.0, 1.0, abs_tol=0.3)
    assert on_axis


def test_bounds(normal):
    assert normal.inside_bounds(1, 1) and not normal.inside_bounds(-0.1, 1)
    assert not normal.inside_bounds(999, 1)


def test_orthogonal_return_path():
    assert orthogonal_return_path(0.0, 0.0, 3.0, 2.0) == [(3.0, 0.0), (3.0, 2.0)]
    assert orthogonal_return_path(3.0, 0.0, 3.0, 2.0) == [(3.0, 2.0)]
    assert orthogonal_return_path(2.0, 2.0, 2.0, 2.0) == []
