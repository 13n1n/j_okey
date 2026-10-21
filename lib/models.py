"""Pydantic domain models: warehouse map (graph + Dijkstra) and dispatcher tasks."""
from __future__ import annotations

import heapq
import math
import uuid
from collections.abc import Callable, Iterator
from datetime import datetime, timezone
from pathlib import Path
from typing import Literal

from pydantic import (BaseModel, ConfigDict, Field, PrivateAttr, computed_field,
                      model_validator)

from lib.protos import RoboProto


class PathNotFound(Exception):
    """No route between two nodes (unknown node or obstacles cut the graph)."""


class Bounds(BaseModel):
    x0: float
    y0: float
    x1: float
    y1: float


class Node(BaseModel):
    id: str
    x: float
    y: float
    type: Literal["path", "target", "parking"] = "path"


class Edge(BaseModel):
    start: Node
    end: Node

    def __iter__(self) -> Iterator[Node]:
        return iter((self.start, self.end))

    @property
    def length(self) -> float:
        return math.hypot(self.end.x - self.start.x, self.end.y - self.start.y)


class MapGraph(BaseModel):
    """Warehouse map as one structure: edges own their endpoint Nodes (the
    nodes list is derived from them), adjacency and search live here too.

    Obstacles are blocked node ids: shortest_path treats every edge through
    a blocked node as infinitely expensive (the node is never entered)."""

    model_config = ConfigDict(arbitrary_types_allowed=True)

    name: str
    bounds: Bounds
    edges: list[Edge]
    # fleet registry injected by the server: serial -> Robot; kept out of dumps
    robots: dict[str, RoboProto] = Field(default_factory=dict, exclude=True)
    _blocked: set[str] = PrivateAttr(default_factory=set)

    @computed_field
    @property
    def nodes(self) -> list[Node]:
        """Nodes used by at least one edge, first-seen order, deduped by id."""
        seen: dict[str, Node] = {}
        for edge in self.edges:
            for node in edge:
                seen.setdefault(node.id, node)
        return list(seen.values())

    @model_validator(mode="before")
    @classmethod
    def _resolve_edge_endpoints(cls, data: object) -> object:
        """Accept the authored format (a `nodes` list + edges as ["a","b"]
        pairs or {"start","end"} id dicts) and the merged model_dump() format
        (edges embedding full nodes); resolve ids into Node dicts."""
        if not isinstance(data, dict) or "edges" not in data:
            return data
        by_id: dict[str, dict] = {}
        for n in data.get("nodes") or []:
            if isinstance(n, dict) and isinstance(n.get("id"), str):
                if n["id"] in by_id:
                    raise ValueError(f"duplicate node id {n['id']!r}")
                by_id[n["id"]] = n
        used: set[str] = set()

        def resolve(end: object) -> object:
            if isinstance(end, str):
                if end not in by_id:
                    raise ValueError(f"edge references unknown node {end!r}")
                used.add(end)
                return by_id[end]
            if isinstance(end, dict) and isinstance(end.get("id"), str):
                used.add(end["id"])
            return end  # already a node dict / Node instance / pydantic's error

        edges = []
        for e in data["edges"]:
            if isinstance(e, (list, tuple)) and len(e) == 2:
                edges.append({"start": resolve(e[0]), "end": resolve(e[1])})
            elif isinstance(e, dict):
                edges.append({"start": resolve(e.get("start")), "end": resolve(e.get("end"))})
            else:
                edges.append(e)  # e.g. an Edge instance; pydantic rejects garbage
        orphans = set(by_id) - used
        if orphans:
            raise ValueError(f"nodes not used by any edge: {sorted(orphans)}")
        return {**data, "edges": edges}

    @classmethod
    def load(cls, path: str | Path) -> "MapGraph":
        return cls.model_validate_json(Path(path).read_text())

    def node(self, node_id: str) -> Node:
        by_id = {n.id: n for n in self.nodes}
        if node_id not in by_id:
            raise KeyError(f"unknown node {node_id!r}")
        return by_id[node_id]

    def parking_ids(self) -> list[str]:
        return sorted(n.id for n in self.nodes if n.type == "parking")

    # --- obstacles ------------------------------------------------------------
    def block(self, node_id: str) -> None:
        """Mark a node impassable (e.g. a stuck robot is standing on it)."""
        self.node(node_id)  # KeyError on unknown ids
        self._blocked.add(node_id)

    def unblock(self, node_id: str) -> None:
        self._blocked.discard(node_id)

    def obstacles(self) -> set[str]:
        """Currently blocked node ids — nodes traffic must not enter."""
        return set(self._blocked)

    # --- search ---------------------------------------------------------------
    def _adjacency(self) -> dict[str, list[tuple[str, Edge]]]:
        """Neighbor -> Edge as traversed: e.end is always the node entered."""
        adj: dict[str, list[tuple[str, Edge]]] = {n.id: [] for n in self.nodes}
        for e in self.edges:
            adj[e.start.id].append((e.end.id, e))
            adj[e.end.id].append((e.start.id, Edge(start=e.end, end=e.start)))
        return adj

    def neighbors(self) -> dict[str, list[str]]:
        """Static adjacency (ignores obstacles): node id -> neighbor ids."""
        return {nid: [n for n, _ in pairs] for nid, pairs in self._adjacency().items()}

    def shortest_path(self, start: str, goal: str,
                      edge_cost: Callable[[Edge], float] | None = None) -> list[str]:
        """Dijkstra over edges; node ids from start to goal inclusive, cost =
        edge_cost (default: metric Edge.length). Obstacle nodes are never
        entered. Raises PathNotFound."""
        cost = edge_cost or (lambda e: e.length)
        adj = self._adjacency()
        if start not in adj or goal not in adj:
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
            for nxt, edge in adj[cur]:
                if nxt in self._blocked:
                    continue
                nd = d + cost(edge)
                if nd < dist.get(nxt, float("inf")):
                    dist[nxt] = nd
                    prev[nxt] = cur
                    heapq.heappush(heap, (nd, nxt))
        raise PathNotFound(f"no route {start!r} -> {goal!r}")


WAIT = "wait"
GRAB = "grab"
DROP = "drop"
ACTIONS = (WAIT, GRAB, DROP)


class Task(BaseModel):
    """One job for one robot: drive to `node`, run `action` there (a timed
    dwell on the robot), with `priority` (higher first, FIFO within equal)."""

    id: str = Field(default_factory=lambda: uuid.uuid4().hex[:8])
    seq: int = 0  # submission order; set by the dispatcher
    priority: int = 0
    node: str
    action: Literal["wait", "grab", "drop"] | None = None
    duration: float = 2.0  # seconds, the dwell for `action`
    status: Literal["queued", "active", "done", "cancelled", "failed"] = "queued"
    created_at: datetime = Field(default_factory=lambda: datetime.now(timezone.utc))
    assigned_to: str | None = None

    def __lt__(self, other: "Task") -> bool:
        """Dispatch order: highest priority first, then FIFO (seq)."""
        return (-self.priority, self.seq) < (-other.priority, other.seq)
