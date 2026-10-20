import math

import pytest

from lib.graph import Graph, PathNotFound
from lib.models import MapGraph


@pytest.fixture
def map_graph() -> MapGraph:
    return MapGraph.load("map/normal.json")


def test_load_normal_map(map_graph):
    assert len(map_graph.nodes) == 31
    assert len(map_graph.edges) == 38
    assert map_graph.parking_ids() == ["n16", "n26", "n36"]


def test_unknown_node_raises(map_graph):
    with pytest.raises(KeyError):
        map_graph.node("nope")


def test_dijkstra_shortest(map_graph):
    g = Graph(map_graph)
    path = g.shortest_path("n00", "n04")
    assert path[0] == "n00" and path[-1] == "n04"
    # every hop must be a real edge
    adj = map_graph.neighbors()
    for a, b in zip(path, path[1:]):
        assert b in adj[a]


def test_dijkstra_symmetry_length(map_graph):
    g = Graph(map_graph)
    assert len(g.shortest_path("n00", "n36")) == len(g.shortest_path("n36", "n00"))


def test_dijkstra_unreachable_raises(map_graph):
    g = Graph(map_graph)
    with pytest.raises(PathNotFound):
        g.shortest_path("n00", "not-a-node")
