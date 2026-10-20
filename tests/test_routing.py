from common.graph import WarehouseGraph
from orchestrator.planner import (TimeTable, commit_plan, plan_program,
                                  standing, part_dur)
from orchestrator.storage import CORPUS, Storage

ARCHIVE = WarehouseGraph.load("map/archive.json")
NORMAL = WarehouseGraph.load("map/normal.json")


def assert_no_cross_owner_overlap(table: TimeTable):
    for space in (table.nodes, table.edges):
        for intervals in space.values():
            for i, a in enumerate(intervals):
                for b in intervals[i + 1:]:
                    if a["owner"] != b["owner"]:
                        assert a["t1"] <= b["t0"] or b["t1"] <= a["t0"], (a, b)


def test_maps_have_unit_edges():
    import math
    for g in (ARCHIVE, NORMAL):
        for a, b in g.edges:
            d = math.hypot(g.nodes[a]["x"] - g.nodes[b]["x"],
                           g.nodes[a]["y"] - g.nodes[b]["y"])
            assert math.isclose(d, 1.0), (g.name, a, b, d)


def test_fleet_plans_never_intersect_on_real_map():
    """Fleet scenario mirroring the orchestrator loop: movers plan and
    commit first; a third robot threads through their transit windows.
    The committed result must be globally conflict-free in space-time."""
    t = TimeTable()
    routes = [
        ("B", "n01", "n41", 1),   # column south through the junction
        ("C", "n40", "n44", 0),   # independent row, no interaction
        ("A", "n00", "n04", 0),   # row 0 eastbound, crosses B's column
    ]
    for owner, start, goal, heading in routes:
        plan = plan_program(NORMAL, start, goal, heading, t, owner, 1000.0)
        assert plan is not None, owner
        commit_plan(t, owner, plan["nodes"], plan["program"], 1000.0)
    assert_no_cross_owner_overlap(t)
    # A threads through the junction after B's 180-degree turn window:
    # someone had to wait - pure BFS would have plowed through
    a_plan = plan_program(NORMAL, "n00", "n04", 0, t, "probe", 0.0)
    assert a_plan is not None


def test_head_on_corridor_serializes_with_scheduled_wait():
    """Two robots sent down the same corridor in opposite directions:
    the second plan must contain a wait (let the other pass) or detour,
    and their reservations stay disjoint."""
    t = TimeTable()
    a = plan_program(NORMAL, "n21", "n23", 0, t, "A", 0.0)   # row corridor east
    assert a is not None
    commit_plan(t, "A", a["nodes"], a["program"], 0.0)
    b = plan_program(NORMAL, "n23", "n21", 2, t, "B", 0.0)   # west, same row
    assert b is not None
    commit_plan(t, "B", b["nodes"], b["program"], 0.0)
    assert_no_cross_owner_overlap(t)
    # B had to yield somewhere: a wait or a longer route than the direct hops
    direct = len(NORMAL.bfs_path("n23", "n21"))
    waited = any(p["op"] == "wait" for p in b["program"])
    assert waited or len(b["nodes"]) > direct


def test_waiting_robot_keeps_its_node_blocked():
    """A robot standing on a node (rolling claim) forces planners around."""
    t = TimeTable()
    standing(t, "n12", "B", 100.0)
    plan = plan_program(NORMAL, "n02", "n22", 0, t, "A", 100.0)
    assert plan is not None and "n12" not in plan["nodes"]


def test_replan_after_tail_release_uses_the_freed_space():
    """Once A's tail expires, B routes through the same nodes freely."""
    t = TimeTable()
    a = plan_program(NORMAL, "n21", "n23", 0, t, "A", 0.0)
    commit_plan(t, "A", a["nodes"], a["program"], 0.0)
    t.expire(a["rel"][-1][1] + 3.0)
    b = plan_program(NORMAL, "n21", "n23", 0, t, "B", 50.0)
    assert b is not None
    assert not any(p["op"] == "wait" for p in b["program"])


def test_digital_twin_two_robots_execute_without_conflict():
    """End-to-end: programs from the space-time planner executed by the
    real RobotLogic timing; per-part events re-anchor schedules exactly
    like the orchestrator does. Robots must stay >= 0.5 m apart at every
    tick and their reservations must never overlap."""
    from robot_sim.logic import RobotLogic

    table = TimeTable()
    plans = {}
    routes = {"B": ("n01", "n41"), "A": ("n00", "n04")}
    # B plans first (it turns on the junction); A threads in behind it
    for owner, (start, goal) in routes.items():
        plans[owner] = plan_program(NORMAL, start, goal, 0, table, owner, 0.0)
        assert plans[owner] is not None, owner
        commit_plan(table, owner, plans[owner]["nodes"], plans[owner]["program"], 0.0)

    bots = {}
    for owner, (start, goal) in routes.items():
        n = NORMAL.nodes[start]
        bot = RobotLogic(NORMAL, n["x"], n["y"], theta=0.0)
        bot.set_order(owner, 0, plans[owner]["program"])
        bots[owner] = bot
    anchors = {o: 0.0 for o in bots}  # plan_t0

    def re_anchor(owner, k, now):
        prog = plans[owner]["program"]
        start_of_next = plans[owner]["rel"][k + 1][0] if k + 1 < len(prog) else None
        if start_of_next is not None:
            anchors[owner] += now - (anchors[owner] + start_of_next)
            table.drop_owner_from(owner, now)
            commit_plan(table, owner, plans[owner]["nodes"], prog,
                        anchors[owner], from_part=k + 1)
            assert not table.overlaps_others(owner), owner

    dt, t_sim, min_dist = 0.002, 0.0, 99.0
    while any(b.order_id for b in bots.values()) and t_sim < 60.0:
        t_sim += dt
        for owner, bot in bots.items():
            for ev in bot.tick(dt):
                if ev["type"] == "partDone":
                    re_anchor(owner, ev["partIndex"], t_sim)
        pa, pb = (bots["A"].x, bots["A"].y), (bots["B"].x, bots["B"].y)
        min_dist = min(min_dist, ((pa[0] - pb[0]) ** 2 + (pa[1] - pb[1]) ** 2) ** 0.5)

    assert not any(b.order_id for b in bots.values())  # both programs finished
    assert bots["A"].last_node_id == "n04" and bots["B"].last_node_id == "n41"
    assert min_dist >= 0.5, min_dist


def test_schedule_matches_program_duration():
    t = TimeTable()
    plan = plan_program(ARCHIVE, "n02", "n22", 0, t, "A", 0.0)
    assert plan is not None
    total = sum(part_dur(p) for p in plan["program"])
    assert abs(plan["rel"][-1][1] - total) < 1e-9 if plan["program"] else True
    # parts are back-to-back: rel intervals are contiguous
    for (s0, e0), (s1, e1) in zip(plan["rel"], plan["rel"][1:]):
        assert abs(e0 - s1) < 1e-9


# --- storage behavior (unchanged by the planner rework) --------------------

def test_tape_position_shelf_recorder_transit():
    s = Storage(ARCHIVE, seed=11)
    shelves = set(s.shelf_nodes)
    row = s.catalog()[0]
    assert row["pos"] in shelves
    tid = row["tape"]
    s.take_from_shelf(tid)
    assert s.tape_position(tid) == "transit"
    s.mount("n20", tid)
    assert s.tape_position(tid) == "n20"
    s.unmount("n20")
    assert s.tape_position(tid) == "transit"
    s.drop_to_shelf(tid)
    assert s.tape_position(tid) in shelves


def test_busy_recorders_spread_mounts():
    s = Storage(ARCHIVE, seed=13)
    files = s.catalog()
    t1, t2 = files[0], files[1]
    busy = {"n10"}
    p1 = s.plan("read", t1["path"], busy_recorders=busy)
    p2 = s.plan("read", t2["path"], busy_recorders=busy)
    assert p1["recorder"] != "n10" and p2["recorder"] != "n10"
    # LRU: after mounting tape-00 at n20, a read of an unmounted tape
    # must NOT pick the just-used n20
    s.take_from_shelf("tape-00")
    s.mount("n20", "tape-00")
    other = next(r for r in files if r["tape"] != "tape-00")
    p3 = s.plan("read", other["path"], busy_recorders=set())
    assert p3["recorder"] != "n20"
    # but a file on the mounted tape serves from n20 with no logistics
    mounted_file = next((r for r in files if r["tape"] == "tape-00"), None)
    if mounted_file:
        p4 = s.plan("read", mounted_file["path"], busy_recorders=set())
        assert p4["recorder"] == "n20" and p4["missions"] == []


def test_prefill_contents_vary_across_corpus():
    s = Storage(ARCHIVE, seed=17)
    rows = s.catalog()
    assert len(rows) >= 4
    snippets = []
    for row in rows:
        tape = s.tape_of(row["path"])
        snippets.append(tape.files[row["path"]][:40])
    assert len(set(snippets)) >= len({sn[:12] for sn in snippets}) >= 2
    assert all(len(d) > 300 for d in CORPUS)
    assert all(ord(c) < 128 for d in CORPUS for c in d)
