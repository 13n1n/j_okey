"""Path planning with node/edge reservations (fleet-level traffic control)."""
from __future__ import annotations

import math

from common.graph import WarehouseGraph

RESERVATION_TTL = 30.0


class Reservations:
    def __init__(self):
        self.locks: dict[tuple, tuple[str, float]] = {}  # key -> (owner, expires_at)

    def acquire(self, key: tuple, owner: str, now: float, ttl: float = RESERVATION_TTL) -> None:
        cur = self.locks.get(key)
        if cur is None or cur[0] == owner or cur[1] < now:
            self.locks[key] = (owner, now + ttl)

    def release_owner(self, owner: str) -> None:
        self.locks = {k: v for k, v in self.locks.items() if v[0] != owner}

    def blocked_for(self, owner: str, now: float) -> tuple[set[str], set[frozenset]]:
        nodes: set[str] = set()
        edges: set[frozenset] = set()
        for (kind, val), (lock_owner, exp) in self.locks.items():
            if lock_owner != owner and exp >= now:
                if kind == "node":
                    nodes.add(val)
                else:
                    edges.add(val)
        return nodes, edges

    def sweep(self, now: float) -> None:
        self.locks = {k: v for k, v in self.locks.items() if v[1] >= now}


def plan_path(graph: WarehouseGraph, start: str, goal: str, owner: str,
              res: Reservations, now: float) -> list[str] | None:
    """BFS avoiding other robots' locks; on success locks the whole route."""
    if start not in graph.nodes or goal not in graph.nodes:
        return None
    blocked_nodes, blocked_edges = res.blocked_for(owner, now)
    blocked_nodes.discard(start)
    path = graph.bfs_path(start, goal, blocked_nodes, blocked_edges)
    if path is None:
        return None
    for a, b in zip(path, path[1:]):
        res.acquire(("edge", frozenset((a, b))), owner, now)
    for n in path:
        res.acquire(("node", n), owner, now)
    return path


class TokenBucket:
    """Rate limiter for outgoing orders (bad-link / throttling demo)."""

    def __init__(self, rate_per_s: float):
        self.rate = rate_per_s
        self.tokens = rate_per_s
        self.updated = 0.0

    def allow(self, now: float) -> bool:
        self.tokens = min(self.rate, self.tokens + (now - self.updated) * self.rate)
        self.updated = now
        if self.tokens >= 1.0:
            self.tokens -= 1.0
            return True
        return False


def far_targets(graph: WarehouseGraph, start: str, min_ratio: float = 0.5) -> list[str]:
    """Reachable nodes at >= min_ratio of max hop distance, excluding thin (cut) spots."""
    dist = graph.distances(start)
    if not dist:
        return []
    dmax = max(dist.values())
    cuts = graph.cut_vertices()
    return [n for n, d in dist.items()
            if d >= max(3, math.floor(dmax * min_ratio)) and n not in cuts]
