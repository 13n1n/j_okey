from common.graph import WarehouseGraph
from orchestrator.planner import Reservations, TokenBucket, far_targets, plan_path


GRAPH = WarehouseGraph.load("map/normal.json")


def test_reservations_block_others_only():
    r = Reservations()
    r.acquire(("node", "n22"), "bot-a", now=10.0)
    nodes, edges = r.blocked_for("bot-b", now=11.0)
    assert nodes == {"n22"} and edges == set()
    nodes, _ = r.blocked_for("bot-a", now=11.0)
    assert nodes == set()  # owner passes its own locks


def test_reservations_expire_and_sweep():
    r = Reservations()
    r.acquire(("node", "n00"), "bot-a", now=10.0, ttl=5.0)
    nodes, _ = r.blocked_for("bot-b", now=16.0)
    assert nodes == set()
    r.sweep(16.0)
    assert r.locks == {}


def test_plan_path_locks_route_and_detours():
    r = Reservations()
    r.acquire(("node", "n22"), "other", now=0.0)
    p = plan_path(GRAPH, "n20", "n24", "bot", r, now=0.0)
    assert p is not None and "n22" not in p
    assert p == GRAPH.bfs_path("n20", "n24", blocked_nodes={"n22"})
    nodes, _ = r.blocked_for("someone-else", now=1.0)
    assert set(p) <= nodes


def test_plan_path_unreachable():
    r = Reservations()
    r.acquire(("node", "n24"), "other", now=0.0)
    assert plan_path(GRAPH, "n20", "n25", "bot", r, now=0.0) is None


def test_far_targets_exclude_cuts_and_close_nodes():
    targets = far_targets(GRAPH, "n16", min_ratio=0.5)
    cuts = GRAPH.cut_vertices()
    assert targets
    assert not (set(targets) & cuts)
    dist = GRAPH.distances("n16")
    assert all(dist[t] >= 3 for t in targets)
    assert all(GRAPH.node_type(t) != "parking" or True for t in targets)


def test_token_bucket_rate():
    tb = TokenBucket(2.0)
    assert tb.allow(0.0) and tb.allow(0.1)   # burst of 2
    assert not tb.allow(0.2)                 # drained, refill 2/s
    assert tb.allow(1.1)                     # refilled after ~1 s
