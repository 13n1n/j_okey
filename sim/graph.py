"""Path search over the warehouse graph (Dijkstra, uniform edge cost)."""
from __future__ import annotations

import heapq
from collections.abc import Callable

from .models import MapGraph


class PathNotFound(Exception):
    pass


class Graph:
    def __init__(self, map_graph: MapGraph, edge_cost: Callable[[str, str], float] | None = None):
        self.map = map_graph
        self._adj = map_graph.neighbors()
        self._edge_cost = edge_cost or (lambda a, b: 1.0)

    def neighbors(self, node_id: str) -> list[str]:
        return self._adj.get(node_id, [])

    def shortest_path(self, start: str, goal: str) -> list[str]:
        """Node ids from start to goal inclusive; raises PathNotFound."""
        if start not in self._adj or goal not in self._adj:
            raise PathNotFound(f"{start!r} -> {goal!r}: node not in graph")
        dist = {start: 0.0}
        prev: dict[str, str] = {}
        heap: list[tuple[float, str]] = [(0.0, start)]
        while heap:
            d, cur = heapq.heappop(heap)
            if cur == goal:
                path = [cur]
                while path[-1] != start:
                    path.append(prev[path[-1]])
                return path[::-1]
            if d > dist.get(cur, float("inf")):
                continue
            for nxt in self._adj[cur]:
                nd = d + self._edge_cost(cur, nxt)
                if nd < dist.get(nxt, float("inf")):
                    dist[nxt] = nd
                    prev[nxt] = cur
                    heapq.heappush(heap, (nd, nxt))
        raise PathNotFound(f"no route {start!r} -> {goal!r}")
