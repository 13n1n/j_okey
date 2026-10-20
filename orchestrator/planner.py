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


# --- sliding claim windows (parallel movement, corridor-safe) -------------

CLAIM_TTL = 15.0
WINDOW_LEGS = 2
REPLAN_AFTER = 10.0
DROP_AFTER = 25.0


def window_free(res: Reservations, route: list[str], pos: int, owner: str,
                now: float, size: int = WINDOW_LEGS) -> int:
    """How many legs ahead of route[pos] are claimable right now (0..size).
    A leg = next node + the edge into it. Never claims others' holds."""
    free = 0
    for i in range(pos + 1, min(pos + 1 + size, len(route))):
        node_key = ("node", route[i])
        edge_key = ("edge", frozenset((route[i - 1], route[i])))
        holder_n = res.locks.get(node_key)
        holder_e = res.locks.get(edge_key)
        if ((holder_n and holder_n[0] != owner and holder_n[1] >= now) or
                (holder_e and holder_e[0] != owner and holder_e[1] >= now)):
            break
        free = i - pos
    return free


def claim_window(res: Reservations, route: list[str], pos: int, owner: str,
                 now: float, size: int = WINDOW_LEGS) -> int:
    """Claim the longest free prefix of the next `size` legs; returns legs
    claimed (0 = contested, robot must wait or reroute)."""
    free = window_free(res, route, pos, owner, now, size)
    for i in range(pos + 1, pos + 1 + free):
        res.acquire(("node", route[i]), owner, now, ttl=CLAIM_TTL)
        res.acquire(("edge", frozenset((route[i - 1], route[i]))), owner, now,
                    ttl=CLAIM_TTL)
    return free


def release_behind(res: Reservations, route: list[str], pos: int, owner: str) -> None:
    """Free nodes/edges the robot has already passed (index <= pos)."""
    for i in range(0, pos + 1):
        cur = res.locks.get(("node", route[i]))
        if cur and cur[0] == owner:
            del res.locks[("node", route[i])]
        if i > 0:
            ekey = ("edge", frozenset((route[i - 1], route[i])))
            ce = res.locks.get(ekey)
            if ce and ce[0] == owner:
                del res.locks[ekey]


def reroute(res: Reservations, graph: WarehouseGraph, route: list[str], pos: int,
            owner: str, now: float) -> list[str] | None:
    """BFS from route[pos] to the route goal avoiding others' claims.
    Keeps the original destination; None if no way through yet."""
    goal = route[-1]
    blocked_nodes, blocked_edges = res.blocked_for(owner, now)
    blocked_nodes.discard(route[pos])
    new = graph.bfs_path(route[pos], goal, blocked_nodes, blocked_edges)
    return new if new else None


def corridor_contested(res: Reservations, graph: WarehouseGraph, route: list[str],
                       pos: int, owner: str, now: float) -> bool:
    """True if the next leg enters a corridor chain whose exit junction is
    held by someone else - reroute via a branch BEFORE committing to it."""
    nxt = route[pos + 1] if pos + 1 < len(route) else None
    if nxt is None or graph.degree(nxt) >= 3 or graph.degree(nxt) == 1:
        return False
    exit_node = graph.corridor_exit(nxt, route[pos])
    if exit_node is None:
        return False
    held = res.locks.get(("node", exit_node))
    return bool(held and held[0] != owner and held[1] >= now)
