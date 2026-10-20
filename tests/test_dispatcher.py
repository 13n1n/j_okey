import uuid

import pytest

from lib.models import DROP, MapGraph, PICK, Task, TaskStep, WAIT
from lib.world import TICK
from server.dispatcher import Dispatcher, get_dispatcher, init_dispatcher
from server.transport import MemoryTransport

MAP = MapGraph.load("map/normal.json")


def make_dispatcher() -> Dispatcher:
    return Dispatcher(f"test-{uuid.uuid4().hex[:6]}", MAP, MemoryTransport())


def _task(tid: str, node: str, priority: int, seq: int) -> Task:
    return Task(id=tid, steps=[TaskStep(node=node)], priority=priority, seq=seq)


def test_task_ordering_priority_then_fifo():
    a, b, c, d = (_task("a", "n00", 1, 0), _task("b", "n01", 5, 1),
                  _task("c", "n02", 1, 2), _task("d", "n03", 5, 3))
    assert min(a, b, c, d) is b  # __lt__: highest priority first
    assert sorted([a, b, c, d]) == [b, d, a, c]  # FIFO within equal priority


def test_queue_is_stdlib_priority_queue():
    d = make_dispatcher()
    t_low = d.submit_task([TaskStep(node="n00")], priority=0)
    t_high = d.submit_task([TaskStep(node="n01")], priority=5)
    assert d._queue.qsize() == 2
    assert [t.id for t in d.queued()] == [t_high.id, t_low.id]
    assert d._next_task() is t_high


def test_remove_queued_is_lazy():
    d = make_dispatcher()
    t1 = d.submit_task([TaskStep(node="n00")], priority=5)
    t2 = d.submit_task([TaskStep(node="n01")], priority=0)
    assert d.remove_queued(t1.id) is True
    assert d.remove_queued(t1.id) is False  # already cancelled
    assert d.queued() == [t2]
    assert d._next_task() is t2  # cancelled entry skipped lazily
    assert t1.status == "cancelled"


def test_singleton_metaclass_memoizes_on_name():
    name = f"memo-{uuid.uuid4().hex[:6]}"
    transport = MemoryTransport()
    d1 = Dispatcher(name, MAP, transport)
    d2 = Dispatcher(name, MAP, MemoryTransport())  # same name -> same instance
    assert d1 is d2
    d3 = Dispatcher(f"other-{uuid.uuid4().hex[:6]}", MAP, transport)
    assert d1 is not d3


def test_singleton_accessor():
    import server.dispatcher as mod
    saved, mod._DISPATCHER = mod._DISPATCHER, None
    try:
        with pytest.raises(RuntimeError):
            get_dispatcher()
        d = init_dispatcher(f"acc-{uuid.uuid4().hex[:6]}", MAP, MemoryTransport())
        assert get_dispatcher() is d
        assert Dispatcher(d.name, MAP, MemoryTransport()) is d  # accessor and metaclass agree
    finally:
        mod._DISPATCHER = saved


def test_serial_assignment_single_active():
    d = make_dispatcher()
    d.spawn_local_robot("r1", "n22")
    d.spawn_local_robot("r2", "n26")
    t1 = d.submit_task([TaskStep(node="n00")], priority=0)
    t2 = d.submit_task([TaskStep(node="n01")], priority=0)
    d.tick(TICK)
    assert t1.status == "active"
    assert t2.status == "queued"
    active = [r for r in d.snapshot()["robots"] if r["orderId"] != "-"]
    assert len(active) == 1  # strictly one order in the fleet


def test_robot_reaches_goal_and_next_starts():
    d = make_dispatcher()
    d.spawn_local_robot("r1", "n22")
    t1 = d.submit_task([TaskStep(node="n00")])
    t2 = d.submit_task([TaskStep(node="n01")])
    for _ in range(int(30 / TICK)):  # 30 s of sim
        d.tick(TICK)
        if t2.status == "done":
            break
    assert t1.status == "done"
    assert t2.status == "done"
    assert d.snapshot()["queuedTasks"] == 0


def test_priority_pick_first():
    d = make_dispatcher()
    d.spawn_local_robot("r1", "n22")
    low = d.submit_task([TaskStep(node="n00")], priority=0)
    high = d.submit_task([TaskStep(node="n01")], priority=9)
    d.tick(TICK)
    assert high.status == "active"
    assert low.status == "queued"


def test_random_event_and_queue_ops():
    d = make_dispatcher()
    d.spawn_local_robot("r1", "n22")
    t = d.spawn_random_event()
    assert len(d.queued()) == 1
    assert d.remove_queued(t.id) is True
    assert d.queued() == []


def test_snapshot_shape():
    d = make_dispatcher()
    d.spawn_local_robot("r1", "n22")
    d.submit_task([TaskStep(node="n00", action=WAIT, duration=1.0)])
    d.tick(TICK)
    snap = d.snapshot()
    robot = snap["robots"][0]
    assert robot["serial"] == "r1"
    assert robot["status"] == "moving"
    assert robot["route"][0] == "n22" and robot["route"][-1] == "n00"
    assert "n00" in robot["actionNodes"]


def test_snapshot_tail_shrinks_and_actions_expire():
    """Driven tail leaves the orange highlight; a passed action node goes
    gray again; the goal stays orange while its action runs."""
    d = make_dispatcher()
    d.spawn_local_robot("r1", "n22")
    d.submit_task([
        TaskStep(node="n23", action=PICK),
        TaskStep(node="n00", action=WAIT, duration=1.0),
    ])
    d.tick(TICK)
    full = d.snapshot()["robots"][0]["route"]
    assert full[0] == "n22" and full[-1] == "n00"
    assert "n23" in d.snapshot()["robots"][0]["actionNodes"]

    # drive past n23 (and its pick action) down to n13
    for _ in range(int(10 / TICK)):
        d.tick(TICK)
        robot = d.snapshot()["robots"][0]
        if robot["lastNodeId"] == "n13":
            break
    robot = d.snapshot()["robots"][0]
    assert robot["lastNodeId"] == "n13"
    assert robot["route"][0] == "n13"          # tail dropped, starts at robot
    assert robot["route"][-1] == "n00"
    assert len(robot["route"]) < len(full)
    assert "n23" not in robot["actionNodes"]   # passed action node is gray again

    # dwell on the goal: that node stays orange until the wait finishes
    for _ in range(int(30 / TICK)):
        d.tick(TICK)
        robot = d.snapshot()["robots"][0]
        if robot["status"] == "waiting":
            break
    robot = d.snapshot()["robots"][0]
    assert robot["status"] == "waiting"
    assert "n00" in robot["actionNodes"]
    assert robot["route"] == ["n00"] or robot["route"] == []

    # order done: no highlight at all
    for _ in range(int(5 / TICK)):
        d.tick(TICK)
    robot = d.snapshot()["robots"][0]
    assert robot["status"] == "idle"
    assert robot["route"] == [] and robot["actionNodes"] == []


def test_auto_events():
    d = make_dispatcher()
    d.spawn_local_robot("r1", "n22")
    d.auto_events = True
    d.tick(TICK)
    assert len(d.queued()) + (1 if d.snapshot()["activeTask"] else 0) >= 1


def test_duplicate_serial_rejected():
    d = make_dispatcher()
    d.spawn_local_robot("r1", "n22")
    with pytest.raises(ValueError):
        d.spawn_local_robot("r1", "n26")
