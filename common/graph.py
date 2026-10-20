"""Warehouse map graph: nodes, edges, BFS pathing, cut vertices, projections."""
from __future__ import annotations

import json
import math
from collections import deque


class WarehouseGraph:
    def __init__(self, data: dict):
        self.name = data["name"]
        self.bounds = data["bounds"]
        self.nodes: dict[str, dict] = {n["id"]: dict(n) for n in data["nodes"]}
        self.edges: list[tuple[str, str]] = [tuple(e) for e in data["edges"]]
        self.adj: dict[str, set[str]] = {nid: set() for nid in self.nodes}
        self.edge_keys: set[frozenset] = set()
        for a, b in self.edges:
            self.adj[a].add(b)
            self.adj[b].add(a)
            self.edge_keys.add(frozenset((a, b)))

    @classmethod
    def load(cls, path: str) -> "WarehouseGraph":
        with open(path) as f:
            return cls(json.load(f))

    def parking_nodes(self) -> list[str]:
        return [n for n, d in self.nodes.items() if d["type"] == "parking"]

    def node_type(self, nid: str) -> str:
        return self.nodes[nid]["type"]

    def degree(self, nid: str) -> int:
        return len(self.adj[nid])

    def bfs_path(
        self,
        start: str,
        goal: str,
        blocked_nodes: set[str] | None = None,
        blocked_edges: set[frozenset] | None = None,
    ) -> list[str] | None:
        """Shortest path start..goal avoiding blocked nodes/edges, None if unreachable."""
        blocked_nodes = blocked_nodes or set()
        blocked_edges = blocked_edges or set()
        if start == goal:
            return [start]
        prev: dict[str, str] = {}
        q = deque([start])
        seen = {start}
        while q:
            cur = q.popleft()
            for nxt in sorted(self.adj[cur]):
                if nxt in seen or nxt in blocked_nodes:
                    continue
                if frozenset((cur, nxt)) in blocked_edges:
                    continue
                seen.add(nxt)
                prev[nxt] = cur
                if nxt == goal:
                    path = [goal]
                    while path[-1] != start:
                        path.append(prev[path[-1]])
                    return list(reversed(path))
                q.append(nxt)
        return None

    def distances(self, start: str) -> dict[str, int]:
        """BFS hop distance from start to every reachable node."""
        dist = {start: 0}
        q = deque([start])
        while q:
            cur = q.popleft()
            for nxt in self.adj[cur]:
                if nxt not in dist:
                    dist[nxt] = dist[cur] + 1
                    q.append(nxt)
        return dist

    def cut_vertices(self) -> set[str]:
        """Articulation points (iterative Tarjan). Removing one splits the graph."""
        disc: dict[str, int] = {}
        low: dict[str, int] = {}
        cuts: set[str] = set()
        counter = [0]
        for root in self.nodes:
            if root in disc:
                continue
            stack = [(root, None, sorted(self.adj[root]))]
            disc[root] = low[root] = counter[0]
            counter[0] += 1
            root_children = 0
            while stack:
                node, parent, neighbors = stack[-1]
                if neighbors:
                    nxt = neighbors.pop()
                    if nxt == parent:
                        continue
                    if nxt in disc:
                        low[node] = min(low[node], disc[nxt])
                    else:
                        disc[nxt] = low[nxt] = counter[0]
                        counter[0] += 1
                        if node == root:
                            root_children += 1
                        stack.append((nxt, node, sorted(self.adj[nxt])))
                else:
                    stack.pop()
                    if parent is not None:
                        low[parent] = min(low[parent], low[node])
                        if parent != root and low[node] >= disc[parent]:
                            cuts.add(parent)
            if root_children > 1:
                cuts.add(root)
        return cuts

    def nearest_node(self, x: float, y: float) -> str:
        return min(
            self.nodes,
            key=lambda n: (self.nodes[n]["x"] - x) ** 2 + (self.nodes[n]["y"] - y) ** 2,
        )

    def nearest_edge_point(self, x: float, y: float) -> tuple[str, str, float, float]:
        """Closest point on the closest edge segment: (node_a, node_b, px, py)."""
        best = None
        for a, b in self.edges:
            ax, ay = self.nodes[a]["x"], self.nodes[a]["y"]
            bx, by = self.nodes[b]["x"], self.nodes[b]["y"]
            dx, dy = bx - ax, by - ay
            t = 0.0 if (dx == 0 and dy == 0) else max(0.0, min(1.0, ((x - ax) * dx + (y - ay) * dy) / (dx * dx + dy * dy)))
            px, py = ax + t * dx, ay + t * dy
            d2 = (x - px) ** 2 + (y - py) ** 2
            if best is None or d2 < best[0]:
                best = (d2, a, b, px, py)
        _, a, b, px, py = best
        return a, b, px, py

    def edge_tolerance(self) -> float:
        """Max distance from edge center to still count as on-path."""
        return 0.25

    def inside_bounds(self, x: float, y: float) -> bool:
        b = self.bounds
        return b["x0"] <= x <= b["x1"] and b["y0"] <= y <= b["y1"]

    def classify(self) -> dict[str, str]:
        """node -> junction (deg>=3, has branches) | corridor (deg 2) |
        deadend (deg 1). Corridor passing needs junctions; deadends queue."""
        return {n: ("junction" if d >= 3 else "corridor" if d == 2 else "deadend")
                for n, d in ((n, self.degree(n)) for n in self.nodes)}

    def corridor_exit(self, start: str, prev: str) -> str | None:
        """Walk a degree-2 chain from start (entered from prev) and return
        the first junction/dead-end node beyond it, or None if start is
        already a junction."""
        if self.degree(start) >= 3:
            return None
        node, back = start, prev
        while self.degree(node) == 2:
            nxt = next(x for x in self.adj[node] if x != back)
            if self.degree(nxt) != 2:
                return nxt
            node, back = nxt, node
        return None


def orthogonal_return_path(x: float, y: float, px: float, py: float) -> list[tuple[float, float]]:
    """Minimal orthogonal (Manhattan, x-then-y) path from (x,y) to projected point (px,py)."""
    pts: list[tuple[float, float]] = []
    if abs(x - px) > 1e-6:
        pts.append((px, y))
    if abs(y - py) > 1e-6:
        pts.append((px, py))
    return pts
