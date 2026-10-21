"""Pydantic domain models: warehouse map (graph + Dijkstra) and dispatcher tasks."""
import heapq
import math
import uuid
from collections.abc import Callable, Iterator
from datetime import datetime, timezone
from pathlib import Path
from typing import Literal

from pydantic import (BaseModel, ConfigDict, Field, computed_field,
                      model_validator)

from lib.protos import RoboProto


class PathNotFound(Exception):
    """No route between two nodes (unknown node or busy traffic cut the
    graph). `blockers` are the robots occupying the traffic-free path —
    the dispatcher may send idle ones away (give way)."""

    def __init__(self, message: str, blockers=()) -> None:
        super().__init__(message)
        self.blockers = list(blockers)


class Bounds(BaseModel):
    x0: float
    y0: float
    x1: float
    y1: float


class Node(BaseModel):
    id: str
    x: float
    y: float
    type: Literal["path", "target", "parking", "shelf", "recorder"] = "path"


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
    nodes list is derived from them), adjacency, fleet and search live here
    too.

    Routing is traffic-aware by default: an edge touching a node no other
    route may enter — any robot's current node (occupied, idle or not) or
    any node still ahead on a robot's route (the driven tail is freed as
    it advances) — costs infinity, so paths never cross busy traffic (an
    infinite total cost means no route -> PathNotFound)."""

    model_config = ConfigDict(arbitrary_types_allowed=True)

    name: str
    bounds: Bounds
    edges: list[Edge]
    # fleet registry injected by the server: serial -> Robot; kept out of dumps
    robots: dict[str, RoboProto] = Field(default_factory=dict, exclude=True)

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

    def occupancy(self, exclude_serial: str | None = None) -> dict[str, list]:
        """Node id -> robots no other route may touch there (except the
        excluded robot's own): every robot's current node — an occupied node
        is blocked, idle or not — plus, per programmed robot, the route
        still ahead of it."""
        occ: dict[str, list] = {}
        for r in self.robots.values():
            if r.serial == exclude_serial:
                continue
            node = r.state.last_node_id or ""
            reserved = {node} if node else set()
            if r.program is not None:
                route = r.program.route()
                head = route.index(node) if node in route else 0
                reserved.update(route[head:])
            for n in reserved:
                occ.setdefault(n, []).append(r)
        return occ

    def busy_nodes(self, exclude_serial: str | None = None) -> set[str]:
        return set(self.occupancy(exclude_serial))

    def nearest_edge(self, x: float, y: float,
                     blocked_nodes: set[str] | frozenset[str] = frozenset(),
                     ) -> tuple[Edge, tuple[float, float], float] | None:
        """Closest edge (skipping those with every endpoint blocked) and the
        closest point on it: (edge, (px, py), distance) — the orthogonal
        anchor an offroad robot rejoins the graph through. None when no
        edge has a free endpoint."""
        best: tuple[Edge, tuple[float, float], float] | None = None
        for e in self.edges:
            if e.start.id in blocked_nodes and e.end.id in blocked_nodes:
                continue
            ax, ay = e.start.x, e.start.y
            dx, dy = e.end.x - ax, e.end.y - ay
            t = max(0.0, min(1.0, ((x - ax) * dx + (y - ay) * dy) / (dx * dx + dy * dy)))
            px, py = ax + t * dx, ay + t * dy
            dist = math.hypot(px - x, py - y)
            if best is None or dist < best[2]:
                best = (e, (px, py), dist)
        return best

    # --- search ---------------------------------------------------------------
    def _adjacency(self) -> dict[str, list[tuple[str, Edge]]]:
        """Neighbor -> Edge as traversed: e.end is always the node entered."""
        adj: dict[str, list[tuple[str, Edge]]] = {n.id: [] for n in self.nodes}
        for e in self.edges:
            adj[e.start.id].append((e.end.id, e))
            adj[e.end.id].append((e.start.id, Edge(start=e.end, end=e.start)))
        return adj

    def neighbors(self) -> dict[str, list[str]]:
        """Static adjacency (ignores traffic): node id -> neighbor ids."""
        return {nid: [n for n, _ in pairs] for nid, pairs in self._adjacency().items()}

    # --- cost functions ---------------------------------------------------------
    @staticmethod
    def traffic_cost(busy: set[str]) -> Callable[[Edge], float]:
        """Edge cost under traffic: infinity on edges touching busy nodes,
        else the metric length."""
        def cost(e: Edge) -> float:
            if e.start.id in busy or e.end.id in busy:
                return math.inf
            return e.length
        return cost

    @staticmethod
    def traffic_cost_away(position: tuple[float, float],
                          busy: set[str]) -> Callable[[Edge], float]:
        """Edge cost that discounts distance: the farther `e.end` is from
        `position`, the cheaper — used to route a give-way move away from
        the robot it clears the path for. Stays positive (Dijkstra-safe)."""
        def cost(e: Edge) -> float:
            if e.start.id in busy or e.end.id in busy:
                return math.inf
            d = math.hypot(e.end.x - position[0], e.end.y - position[1])
            return e.length / (1.0 + d)
        return cost

    def shortest_path(self, start: str, goal: str,
                      edge_cost: Callable[[Edge], float] | None = None,
                      exclude_serial: str | None = None) -> list[str]:
        """Dijkstra over edges; node ids from start to goal inclusive, cost =
        edge_cost (default: MapGraph.traffic_cost over busy nodes — see
        occupancy). start == goal is the stay move (cost 1 — the dispatcher
        compiles it as a 1 s wait on the node). Raises PathNotFound —
        including when the only route would cross busy traffic; the
        exception then carries the blockers on the traffic-free path."""
        if start == goal:
            return [start]
        busy = self.busy_nodes(exclude_serial)
        busy.discard(start)  # the start node is where this robot stands —
        # others' claims on it are exactly why it may need to drive out
        cost = edge_cost or self.traffic_cost(busy)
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
                nd = d + cost(edge)
                if nd < dist.get(nxt, float("inf")):
                    dist[nxt] = nd
                    prev[nxt] = cur
                    heapq.heappush(heap, (nd, nxt))
        raise PathNotFound(f"no route {start!r} -> {goal!r}",
                           self._static_blockers(start, goal, exclude_serial))

    def _static_blockers(self, start: str, goal: str,
                         exclude_serial: str | None) -> list:
        """Robots occupying the traffic-free path: who is in the way."""
        try:
            static = self.shortest_path(start, goal, edge_cost=lambda e: e.length)
        except PathNotFound:
            return []  # not even a physical route exists
        occ = self.occupancy(exclude_serial)
        seen, blockers = set(), []
        for n in static:
            for r in occ.get(n, ()):
                if id(r) not in seen:
                    seen.add(id(r))
                    blockers.append(r)
        return blockers


WAIT = "wait"
GRAB = "grab"
DROP = "drop"
ACTIONS = (WAIT, GRAB, DROP)


class Task(BaseModel):
    """One job for one robot: drive to `node`, run `action` there (a timed
    dwell on the robot), with `priority` (higher first, FIFO within equal).
    `ref` are predecessor tasks: this one is routed only once every ref is
    done (and inherits failed/cancelled from them)."""

    id: str = Field(default_factory=lambda: uuid.uuid4().hex[:8])
    seq: int = 0  # submission order; set by the dispatcher
    priority: int = 0
    node: str
    action: Literal["wait", "grab", "drop"] | None = None
    duration: float = 2.0  # seconds, the dwell for `action`
    status: Literal["queued", "active", "done", "cancelled", "failed"] = "queued"
    created_at: datetime = Field(default_factory=lambda: datetime.now(timezone.utc))
    assigned_to: str | None = None
    preferred: str | None = None  # directed order: only this robot may take it
    ref: list["Task"] = Field(default_factory=list)  # predecessors (by identity)

    def __lt__(self, other: "Task") -> bool:
        """Dispatch order: highest priority first, then FIFO (seq)."""
        return (-self.priority, self.seq) < (-other.priority, other.seq)
