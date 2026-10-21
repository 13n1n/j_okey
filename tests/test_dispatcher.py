import uuid

import pytest

from lib.models import MapGraph, Task
from lib.protos import RoboProto
from lib.rpc import AgvPosition, State
from server.dispatcher import Dispatcher

MAP = MapGraph.load("map/normal.json")  # read-only lookups (coords, nodes)


def make_dispatcher() -> Dispatcher:
    # fresh map per test: the fleet lives on it (map.robots)
    return Dispatcher(f"test-{uuid.uuid4().hex[:6]}",
                      map_graph=MapGraph.load("map/normal.json"))


def add_robot(d: Dispatcher, serial: str, node_id: str = "n22") -> None:
    """Register a robot and feed its first idle State (as a real one would
    report over MQTT after startup)."""
    node = MAP.node(node_id)
    d.register(serial, node_id)
    d._on_state(serial, State(serial_number=serial, last_node_id=node_id,
                              agv_position=AgvPosition(x=node.x, y=node.y,
                                                       theta=0.0)))


def report(d: Dispatcher, serial: str, program_id: str = "",
           node_id: str = "n22") -> None:
    """Feed one State for `serial` (program echo / progress / completion)."""
    node = MAP.node(node_id)
    d._on_state(serial, State(serial_number=serial, program_id=program_id,
                              last_node_id=node_id,
                              agv_position=AgvPosition(x=node.x, y=node.y,
                                                       theta=0.0)))


def _task(node: str, priority: int, seq: int) -> Task:
    return Task(node=node, priority=priority, seq=seq)


def test_task_ordering_priority_then_fifo():
    a, b, c, d = (_task("n00", 1, 0), _task("n01", 5, 1),
                  _task("n02", 1, 2), _task("n03", 5, 3))
    assert min(a, b, c, d) is b  # __lt__: highest priority first
    assert sorted([a, b, c, d]) == [b, d, a, c]  # FIFO within equal priority


def test_queue_is_stdlib_priority_queue():
    d = make_dispatcher()
    t_low = d.submit_task("n00", priority=0)
    t_high = d.submit_task("n01", priority=5)
    assert d._queue.qsize() == 2
    assert [t.id for t in d.queued()] == [t_high.id, t_low.id]
    assert d._next_task() is t_high


def test_remove_queued_is_lazy():
    d = make_dispatcher()
    t1 = d.submit_task("n00", priority=5)
    t2 = d.submit_task("n01", priority=0)
    assert d.remove_queued(t1.id) is True
    assert d.remove_queued(t1.id) is False  # already cancelled
    assert d.queued() == [t2]
    assert d._next_task() is t2  # cancelled entry skipped lazily
    assert t1.status == "cancelled"


def test_singleton_metaclass_memoizes_on_name():
    name = f"memo-{uuid.uuid4().hex[:6]}"
    d1 = Dispatcher(name, map_graph=MapGraph.load("map/normal.json"))
    d2 = Dispatcher(name, map_graph=MapGraph.load("map/normal.json"))  # same name -> same instance
    assert d1 is d2
    d3 = Dispatcher(f"other-{uuid.uuid4().hex[:6]}",
                    map_graph=MapGraph.load("map/normal.json"))
    assert d1 is not d3


def test_singleton_construction_is_thread_safe(monkeypatch):
    import threading
    from unittest.mock import Mock

    constructions = []

    def fake_broker(*a, **k):
        constructions.append(1)
        return Mock()

    monkeypatch.setattr("server.dispatcher.connect_broker", fake_broker)
    name = f"thr-{uuid.uuid4().hex[:6]}"
    made = []

    def construct():
        made.append(Dispatcher(name, map_graph=MapGraph.load("map/normal.json")))

    threads = [threading.Thread(target=construct) for _ in range(8)]
    for t in threads:
        t.start()
    for t in threads:
        t.join()
    assert all(d is made[0] for d in made)  # one instance for all threads
    assert constructions == [1]  # exactly one cold construction


def test_ghost_states_ignored():
    d = make_dispatcher()
    d._on_state("unknown-robot", State(serial_number="unknown-robot"))
    assert d.serials() == []  # no self-registration: server restart leaves no ghosts


def test_register_then_states_update_record():
    d = make_dispatcher()
    d.register("r1", "n22")
    assert isinstance(d.map.robots["r1"], RoboProto)  # Robot satisfies the protocol
    assert d.serials() == ["r1"]
    snap = d.snapshot()["robots"][0]
    assert snap["status"] == "offline"  # registered but no telemetry yet
    d._on_state("r1", State(serial_number="r1", last_node_id="n22"))
    assert d.snapshot()["robots"][0]["lastNodeId"] == "n22"


def test_compile_rotations_and_moves():
    d = make_dispatcher()
    task = Task(id="t1", node="n12", action="grab", duration=3.0)  # north then dwell
    program = d._compile(task, "r1", "n22", heading=0.0)  # facing east
    ops = [(p.op, p.deg, p.node, p.seconds) for p in program.parts]
    assert ops == [("rotate", 90.0, None, None),
                   ("move", None, "n12", None),
                   ("grab", None, None, 3.0)]
    assert program.route() == ["n12"]
    assert program.dwell_part().op == "grab"  # type: ignore[union-attr]


def test_compile_straight_no_rotate():
    d = make_dispatcher()
    task = Task(id="t2", node="n23")  # east, robot faces east
    program = d._compile(task, "r1", "n22", heading=0.0)
    assert [p.op for p in program.parts] == ["move"]


def test_task_assigned_on_submit_to_idle_robot():
    d = make_dispatcher()
    add_robot(d, "r1", "n22")
    t = d.submit_task("n00")
    assert t.status == "active" and t.assigned_to == "r1"
    assert d.snapshot()["activeTask"] == t.id


def test_queued_until_a_robot_reports_idle():
    d = make_dispatcher()
    t = d.submit_task("n00")  # no robot yet
    assert t.status == "queued"
    add_robot(d, "r1", "n22")  # first telemetry triggers assignment
    assert t.status == "active"


def test_assigns_to_any_idle_robot():
    d = make_dispatcher()
    add_robot(d, "r1", "n22")
    add_robot(d, "r2", "n26")
    t1 = d.submit_task("n00")
    report(d, "r1", program_id=t1.id)  # r1 echoes acceptance -> busy
    # n36 is off r1's route whichever of the two tied 4-hop paths it took
    t2 = d.submit_task("n36")
    report(d, "r2", program_id=t2.id)  # r2 echoes acceptance -> busy
    assert t1.assigned_to == "r1" and t2.assigned_to == "r2"
    assert all(r["programId"] != "-" for r in d.snapshot()["robots"])


def test_completion_finishes_task_and_frees_robot():
    d = make_dispatcher()
    add_robot(d, "r1", "n22")
    t1 = d.submit_task("n00")
    report(d, "r1", program_id=t1.id)  # accepted
    report(d, "r1", program_id="", node_id="n00")  # finished at the goal
    assert t1.status == "done"
    assert d.snapshot()["activeTask"] is None
    t2 = d.submit_task("n01")
    assert t2.status == "active"  # r1 idle again -> reassigned


def test_no_reassignment_before_acceptance():
    d = make_dispatcher()
    add_robot(d, "r1", "n22")
    t1 = d.submit_task("n00")
    t2 = d.submit_task("n01")  # t1's acceptance still in flight
    assert t1.status == "active" and t2.status == "queued"
    assert d.map.robots["r1"].task_id == t1.id  # t1 not overwritten, not leaked
    report(d, "r1", program_id="")  # stale idle blip (pre-acceptance) must not steal t2
    assert t2.status == "queued" and d.map.robots["r1"].task_id == t1.id
    report(d, "r1", program_id=t1.id)  # acceptance
    report(d, "r1", program_id="", node_id="n00")  # real completion -> t2 chains to r1
    assert t1.status == "done" and t2.status == "active"


def test_blocked_task_reenqueues_until_traffic_clears():
    d = make_dispatcher()
    add_robot(d, "r1", "n24")
    keep = d.submit_task("n26")  # r1's route [n24, n25, n26] owns the gateway n25
    assert keep.status == "active"
    add_robot(d, "r2", "n22")
    blocked = d.submit_task("n26")  # only access is through busy n25
    assert blocked.status == "queued"  # re-enqueued, not failed
    assert d.map.robots["r2"].task_id is None
    report(d, "r1", program_id=keep.id)
    report(d, "r1", program_id="", node_id="n26")  # gateway freed
    assert blocked.status == "active"  # retried on the completion trigger


def test_dependency_gates_routing():
    d = make_dispatcher()
    add_robot(d, "r1", "n22")
    t1 = d.submit_task("n00")
    t2 = d.submit_task("n01", ref=[t1.id])  # n01 is on t1's route, so wait for done
    assert t2.ref[0] is t1  # live object, not a copy
    assert t1.status == "active" and t2.status == "queued"
    report(d, "r1", program_id=t1.id)
    report(d, "r1", program_id="", node_id="n00")
    assert t1.status == "done" and t2.status == "active"  # dep done -> routes


def test_unready_high_priority_does_not_block_ready_low():
    d = make_dispatcher()
    add_robot(d, "r1", "n22")
    t1 = d.submit_task("n00")  # r1 busy with it (task_id set: not idle)
    high = d.submit_task("n26", priority=9, ref=[t1.id])
    add_robot(d, "r2", "n24")  # a second, idle robot
    low = d.submit_task("n36", priority=0)
    assert high.status == "queued" and low.status == "active"


def test_unknown_dependency_rejected():
    d = make_dispatcher()
    with pytest.raises(ValueError, match="unknown dependency"):
        d.submit_task("n00", ref=["ghost"])


def test_journal_contains_all_tasks():
    d = make_dispatcher()
    t1 = d.submit_task("n00")
    t2 = d.submit_task("n01")
    assert d.remove_queued(t2.id) is True
    assert set(d.journal) == {t1.id, t2.id}  # queued + cancelled alike
    assert [t.id for t in d.task_history()] == [t1.id, t2.id]


def test_cancelled_task_cancels_dependents():
    d = make_dispatcher()
    t1 = d.submit_task("n00")
    t2 = d.submit_task("n01", ref=[t1.id])
    t3 = d.submit_task("n02", ref=[t2.id])
    lone = d.submit_task("n03")
    assert d.remove_queued(t1.id) is True
    assert t2.status == "cancelled" and t3.status == "cancelled"  # inherited
    assert lone.status == "queued"  # unrelated task untouched
    assert d.queued() == [lone]


def test_failed_task_fails_dependents():
    d = make_dispatcher()
    t1 = d.submit_task("n00")
    t2 = d.submit_task("n01", ref=[t1.id])
    t1.status = "failed"  # no failure source exists yet; drive the mechanism
    d._propagate(t1, "failed")
    assert t2.status == "failed"


def test_priority_pick_first():
    d = make_dispatcher()
    low = d.submit_task("n00", priority=0)
    high = d.submit_task("n01", priority=9)
    assert low.status == high.status == "queued"  # nobody to run them yet
    add_robot(d, "r1", "n22")  # one robot reports idle
    assert high.status == "active" and high.assigned_to == "r1"
    assert low.status == "queued"


def test_snapshot_tail_shrinks_and_goal_orange():
    d = make_dispatcher()
    add_robot(d, "r1", "n22")
    t = d.submit_task("n00", action="wait", duration=1.0, priority=5)
    report(d, "r1", program_id=t.id)
    full = d.snapshot()["robots"][0]["route"]
    assert full[0] == "n22" and full[-1] == "n00"
    assert d.snapshot()["robots"][0]["actionNodes"] == ["n00"]
    report(d, "r1", program_id=t.id, node_id="n12")  # passed at least one node
    robot = d.snapshot()["robots"][0]
    assert robot["route"][0] == robot["lastNodeId"]  # tail dropped
    assert len(robot["route"]) < len(full)
    assert robot["actionNodes"] == ["n00"]  # future dwell keeps the goal orange


def test_remove_robot_cancels_task_and_clears_fleet():
    d = make_dispatcher()
    add_robot(d, "r1", "n22")
    add_robot(d, "r2", "n26")
    t = d.submit_task("n00")
    report(d, "r1", program_id=t.id)
    assert t.status == "active"
    assert d.remove_robot("r1") is True
    assert d.remove_robot("r1") is False
    assert d.serials() == ["r2"]
    assert d._active_task_id is None
    assert t.status == "cancelled"


def test_duplicate_serial_rejected():
    d = make_dispatcher()
    d.register("r1", "n22")
    with pytest.raises(ValueError):
        d.register("r1", "n26")


def test_auto_events():
    d = make_dispatcher()
    add_robot(d, "r1", "n22")
    d.auto_events = True
    report(d, "r1")  # any idle state with an empty queue spawns an event
    assert len(d.queued()) + (1 if d.snapshot()["activeTask"] else 0) >= 1
