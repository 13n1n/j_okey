import pytest

from sim.dispatcher import Dispatcher, TaskQueue, get_dispatcher, init_dispatcher
from sim.models import DROP, MapGraph, PICK, Task, TaskStep, WAIT
from sim.transport import MemoryTransport
from sim.world import TICK

MAP = MapGraph.load("map/normal.json")


def make_dispatcher() -> Dispatcher:
    return Dispatcher(MAP, MemoryTransport())


def test_priority_order_fifo_within_priority():
    q = TaskQueue()
    a = Task(id="a", steps=[TaskStep(node="n00")], priority=1)
    b = Task(id="b", steps=[TaskStep(node="n01")], priority=5)
    c = Task(id="c", steps=[TaskStep(node="n02")], priority=1)
    d = Task(id="d", steps=[TaskStep(node="n03")], priority=5)
    for t in (a, b, c, d):
        q.push(t)
    assert [t.id for t in q.peek_order()] == ["b", "d", "a", "c"]
    assert q.pop().id == "b"
    q.reprioritize("a", 9)
    assert q.pop().id == "a"
    assert q.pop().id == "d"
    assert q.pop().id == "c"
    assert q.pop() is None


def test_remove_and_len():
    q = TaskQueue()
    t = Task(steps=[TaskStep(node="n00")])
    q.push(t)
    assert len(q) == 1
    assert q.remove(t.id) is True
    assert q.remove(t.id) is False
    assert len(q) == 0
    assert t.status == "cancelled"


def test_singleton_accessor():
    import sim.dispatcher as mod
    saved = mod._DISPATCHER
    mod._DISPATCHER = None
    try:
        with pytest.raises(RuntimeError):
            get_dispatcher()
        d = init_dispatcher(MAP, MemoryTransport())
        assert get_dispatcher() is d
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
    assert len(d.queue()) == 1
    d.reprioritize(t.id, 7)
    assert d.queue()[0].priority == 7
    assert d.remove_queued(t.id) is True
    assert d.queue() == []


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
    assert len(d.queue()) + (1 if d.snapshot()["activeTask"] else 0) >= 1


def test_duplicate_serial_rejected():
    d = make_dispatcher()
    d.spawn_local_robot("r1", "n22")
    with pytest.raises(ValueError):
        d.spawn_local_robot("r1", "n26")
