"""Space-time path planning: interval reservations + timed A*.

A route is planned once, statically, against a time table of
(node/edge, [t_enter, t_leave)) intervals owned by every robot. The
planner may SCHEDULE WAITS on nodes (a `wait S` part), so a node another
robot has already left is free again - the tail of a moving robot's path
is never carried behind it. Robots blindly execute the resulting program
(go forward 1 / turn +-90 / wait S); the orchestrator re-anchors the
schedule from per-part completion messages.

Timing mirrors robot_sim.logic exactly (LIN_SPEED 1.5 units/s, 140 deg/s),
1 unit = one edge hop = 1 map meter.
"""
from __future__ import annotations

import heapq
import math
from itertools import count

from common.graph import WarehouseGraph

# --- motion constants (keep in sync with robot_sim.logic) ----------------
LIN_SPEED = 1.5              # units/s
ROT_SPEED = 140.0            # deg/s
GO_T = 1.0 / LIN_SPEED       # one edge hop = 0.667 s  (< 1 s per contract)
TURN_T = 90.0 / ROT_SPEED    # one 90-deg turn = 0.643 s
PAD = 0.10                   # reservation margin per departure (link jitter)
MIN_HOLD = 2 * TURN_T + GO_T + PAD  # min node hold while turning + leaving
HORIZON = 45.0               # max plan duration (s) incl. scheduled waits
DROP_AFTER = 25.0            # stuck in pause/replan loops -> drop the route
WAIT_STEP = 0.5              # scheduled wait granularity (s)
GOAL_HOLD = 2.0              # goal node stays reserved after arrival
STAND_TTL = 5.0              # standing (idle/paused) node reservation

DIRS = [(1.0, 0.0), (0.0, 1.0), (-1.0, 0.0), (0.0, -1.0)]  # headings 0..3: E,N,W,S


def heading_of(dx: float, dy: float) -> int:
    for i, (ex, ey) in enumerate(DIRS):
        if abs(dx - ex) < 0.1 and abs(dy - ey) < 0.1:
            return i
    return 0


def heading_from_theta(theta: float) -> int:
    return int(round(theta / (math.pi / 2))) % 4


class TimeTable:
    """Interval reservations: key -> [{owner, t0, t1}]."""

    def __init__(self):
        self.nodes: dict[str, list[dict]] = {}
        self.edges: dict[frozenset, list[dict]] = {}

    @staticmethod
    def _free(intervals: list[dict], owner: str, t0: float, t1: float) -> bool:
        for iv in intervals:
            if iv["owner"] == owner:
                continue
            if iv.get("rolling"):
                # a standing robot's rolling claim blocks any plan through
                # its node, however far into the future: planners must not
                # bet on the robot leaving when its TTL seams open. The
                # claim only vanishes when the robot departs (drop_owner)
                # or dies and stops renewing (expire).
                if iv["t0"] < t1:
                    return False
                continue
            if iv["t1"] > t0 and iv["t0"] < t1:
                return False
        return True

    @staticmethod
    def _add(table: dict, key, owner: str, t0: float, t1: float) -> None:
        if t1 > t0:
            table.setdefault(key, []).append({"owner": owner, "t0": t0, "t1": t1})

    def node_free(self, node: str, owner: str, t0: float, t1: float) -> bool:
        return self._free(self.nodes.get(node, []), owner, t0, t1)

    def edge_free(self, edge: frozenset, owner: str, t0: float, t1: float) -> bool:
        return self._free(self.edges.get(edge, []), owner, t0, t1)

    def add_node(self, node: str, owner: str, t0: float, t1: float) -> None:
        self._add(self.nodes, node, owner, t0, t1)

    def add_edge(self, edge: frozenset, owner: str, t0: float, t1: float) -> None:
        self._add(self.edges, edge, owner, t0, t1)

    def drop_owner(self, owner: str) -> None:
        """Remove every interval of owner (robot died / route dropped)."""
        for table in (self.nodes, self.edges):
            for key in list(table):
                table[key] = [iv for iv in table[key] if iv["owner"] != owner]
                if not table[key]:
                    del table[key]

    def drop_owner_from(self, owner: str, t: float) -> None:
        """Drop owner intervals that are still future - executed tail stays
        until it expires naturally (cheap audit trail), then vanishes."""
        for table in (self.nodes, self.edges):
            for key in list(table):
                table[key] = [iv for iv in table[key]
                              if not (iv["owner"] == owner and iv["t0"] >= t)]
                if not table[key]:
                    del table[key]

    def expire(self, now: float) -> None:
        """Forget intervals fully in the past - the tail must not linger."""
        for table in (self.nodes, self.edges):
            for key in list(table):
                table[key] = [iv for iv in table[key] if iv["t1"] >= now]
                if not table[key]:
                    del table[key]

    def overlaps_others(self, owner: str) -> bool:
        """True if any of owner's intervals overlaps someone else's
        (used after schedule re-anchoring to detect late drift conflicts)."""
        for table in (self.nodes, self.edges):
            for intervals in table.values():
                mine = [iv for iv in intervals if iv["owner"] == owner]
                if not mine:
                    continue
                for iv in intervals:
                    if iv["owner"] != owner and any(
                            a["t0"] < iv["t1"] and iv["t0"] < a["t1"] for a in mine):
                        return True
        return False


def _turn_parts(cur_h: int, want_h: int) -> list[dict]:
    """+-90-degree turns only (orchestrator's allowed primitive set)."""
    k = (want_h - cur_h) % 4
    if k == 1:
        return [{"op": "turn", "deg": 90}]
    if k == 3:
        return [{"op": "turn", "deg": -90}]
    if k == 2:
        return [{"op": "turn", "deg": 90}, {"op": "turn", "deg": 90}]
    return []


def plan_program(graph: WarehouseGraph, start: str, goal: str, heading: int,
                 table: TimeTable, owner: str, t0: float,
                 horizon: float = HORIZON) -> dict | None:
    """Time-aware A* from start to goal.

    Returns {"nodes": [...], "program": [parts], "rel": [(s,e), ...],
    "t_end": float} with `rel` part schedule relative to t0, or None if
    the goal cannot be reached within the horizon (planner always waits,
    so this means: goal occupied/reachable only too far in the future).
    """
    if start not in graph.nodes or goal not in graph.nodes:
        return None
    if start == goal:
        return {"nodes": [start], "program": [], "rel": [], "t_end": t0}

    dist = graph.distances(goal)
    if goal not in dist:
        return None
    h_min = GO_T + TURN_T  # admissible: any hop needs >= one go + one turn

    tick = count()
    # heap: (f, seq, t, node, heading)
    open_heap = [(dist[start] * h_min, next(tick), t0, start, heading)]
    came: dict[tuple, tuple | None] = {(start, heading): None}  # state -> (prev, parts)
    done: set[tuple] = set()

    while open_heap:
        _, _, t, node, h = heapq.heappop(open_heap)
        if (node, h) in done:
            continue
        done.add((node, h))
        if node == goal:
            return _reconstruct(came, (node, h), t0)
        if t - t0 > horizon:
            continue
        for nxt in sorted(graph.adj[node]):
            edge = frozenset((node, nxt))
            want_h = heading_of(graph.nodes[nxt]["x"] - graph.nodes[node]["x"],
                                graph.nodes[nxt]["y"] - graph.nodes[node]["y"])
            turns = _turn_parts(h, want_h)
            for wait_s in _wait_options(t, t0, horizon):
                t_dep = t + wait_s + len(turns) * TURN_T
                t_arr = t_dep + GO_T
                if t_arr - t0 > horizon:
                    break
                if not table.node_free(node, owner, t, t_arr):
                    break  # standing here is already blocked further out
                if (table.edge_free(edge, owner, t_dep, t_arr + PAD) and
                        table.node_free(nxt, owner, t_arr, t_arr + MIN_HOLD)):
                    parts = ([{"op": "wait", "seconds": wait_s}] if wait_s > 0 else []) \
                        + turns + [{"op": "go", "dir": "forward", "units": 1, "node": nxt}]
                    key = (nxt, want_h)
                    if key not in done and key not in came:
                        came[key] = ((node, h), parts)
                        heapq.heappush(open_heap,
                                       (t_arr + dist[nxt] * h_min, next(tick), t_arr, nxt, want_h))
                    break  # earliest feasible departure dominates later ones
    return None


def _wait_options(t: float, t0: float, horizon: float):
    """Scheduled waits on the current node: 0 s, 0.5 s, 1.0 s, ... capped."""
    yield 0.0
    w = WAIT_STEP
    while t + w - t0 <= horizon:
        yield w
        w += WAIT_STEP


def _reconstruct(came: dict, state: tuple, t0: float) -> dict:
    states = []
    while state is not None:
        states.append(state)
        entry = came[state]
        state = entry[0] if entry else None
    states.reverse()
    nodes = [s[0] for s in states]
    program: list[dict] = []
    for s in states[1:]:
        program.extend(came[s][1])
    program = _merge_waits(program)
    rel: list[tuple[float, float]] = []
    t = 0.0
    for p in program:
        d = part_dur(p)
        rel.append((t, t + d))
        t += d
    return {"nodes": nodes, "program": program, "rel": rel, "t_end": t0 + t}


def _merge_waits(program: list[dict]) -> list[dict]:
    out: list[dict] = []
    for p in program:
        if (p["op"] == "wait" and out and out[-1]["op"] == "wait"):
            out[-1] = {"op": "wait", "seconds": out[-1]["seconds"] + p["seconds"]}
        else:
            out.append(dict(p))
    return out


def part_dur(p: dict) -> float:
    if p["op"] == "go":
        return float(p.get("units", 1)) / LIN_SPEED
    if p["op"] == "turn":
        return abs(float(p.get("deg", 90))) / ROT_SPEED
    return float(p.get("seconds", 0.0))


def commit_plan(table: TimeTable, owner: str, nodes: list[str], program: list[dict],
                t0: float, from_part: int = 0) -> None:
    """Write the program's intervals into the table. A node is reserved
    from arrival until landing on the NEXT node (turns/waits at it and the
    departure traversal included); an edge is reserved for the go plus PAD.
    Parts before `from_part` are already executed: their clocks still run
    (the caller re-anchors t0), but no intervals are emitted for them."""
    cur = nodes[0]
    t = t0
    t_node = t0  # standing on cur since this time
    for i, p in enumerate(program):
        d = part_dur(p)
        if p["op"] == "go":
            nxt = str(p.get("node", cur))
            t_end = t + d
            if i >= from_part:
                table.add_edge(frozenset((cur, nxt)), owner, t, t_end + PAD)
                table.add_node(cur, owner, t_node, t_end)
            cur = nxt
            t = t_end
            t_node = t_end
        else:  # turn / wait: still standing on cur, just later
            t += d
    # goal hold is ROLLING: the robot stands there after arrival until it
    # departs; later planners must not thread behind the nominal 2 s hold
    lst = table.nodes.setdefault(cur, [])
    lst.append({"owner": owner, "t0": t_node, "t1": t + GOAL_HOLD, "rolling": True})


def standing(table: TimeTable, node: str, owner: str, now: float) -> None:
    """A robot without a route occupies its node with a rolling claim
    (renewed by the orchestrator loop, replaced here - no accumulation)."""
    lst = [iv for iv in table.nodes.get(node, []) if iv["owner"] != owner]
    lst.append({"owner": owner, "t0": now, "t1": now + STAND_TTL, "rolling": True})
    table.nodes[node] = lst


def bridge_stand(table: TimeTable, node: str, owner: str, now: float,
                 until: float) -> None:
    """Cover the link-latency gap between 'now' and the program start on
    the start node - but only if nobody else holds that span (mid-edge
    replans can land on a node someone else's schedule still claims)."""
    if table.node_free(node, owner, now, until):
        table.add_node(node, owner, now, until)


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
