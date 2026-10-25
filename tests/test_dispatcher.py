import math
import time
import uuid

import pytest

from lib.agent import RobotAgent
from lib.models import MapGraph, PathNotFound, Task
from lib.protos import RoboProto
from lib.rpc import AgvPosition, State
from lib.world import TICK, Body, PhysicalWorld
from server.dispatcher import ACCEPT_GRACE, HOLD_GRACE, Dispatcher
from server.transport import MqttTransport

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
           node_id: str = "n22", gated: bool = False,
           part_index: int = 0) -> None:
    """Feed one State for `serial` (program echo / progress / completion)."""
    node = MAP.node(node_id)
    d._on_state(serial, State(serial_number=serial, program_id=program_id,
                              part_index=part_index, last_node_id=node_id,
                              gated=gated,
                              agv_position=AgvPosition(x=node.x, y=node.y,
                                                       theta=0.0)))


def _task(node: str, priority: int, seq: int) -> Task:
    return Task(node=node, priority=priority, seq=seq)


def test_task_ordering_priority_then_fifo():
    a, b, c, d = (_task("n00", 1, 0), _task("n01", 5, 1),
                  _task("n02", 1, 2), _task("n03", 5, 3))
    assert min(a, b, c, d) is b  # __lt__: highest priority first
    assert sorted([a, b, c, d]) == [b, d, a, c]  # FIFO within equal priority


def test_dispatch_order_priority_first():
    d = make_dispatcher()
    t_low = d.submit_task("n00", priority=0)
    t_high = d.submit_task("n01", priority=5)
    assert [t.id for t in d.queued()] == [t_high.id, t_low.id]
    add_robot(d, "r1", "n22")  # one robot reports idle
    assert t_high.status == "active" and t_low.status == "queued"


def test_remove_queued_cancels():
    d = make_dispatcher()
    t1 = d.submit_task("n00", priority=5)
    t2 = d.submit_task("n01", priority=0)
    assert d.remove_queued(t1.id) is True
    assert d.remove_queued(t1.id) is False  # already cancelled
    assert d.queued() == [t2]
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


# --- offroad rejoin (e.g. after manual control) -----------------------------
def test_compile_offroad_rejoins_orthogonally():
    d = make_dispatcher()
    task = Task(id="t9", node="n20")
    # offroad east of the n23–n13 column edge: 0.4 m orthogonal hop onto
    # it, then along the edge up to n13 (0.1 m from the landing point)
    program = d._compile(task, "r1", "n22", heading=0.0, position=(3.1, 3.4))
    ops = [(p.op, p.deg, p.meters, p.node) for p in program.parts]
    assert ops[0] == ("move", None, 0.4, None)     # blind orthogonal hop
    assert ops[1] == ("rotate", 90.0, None, None)  # face north, along the edge
    assert ops[2] == ("move", None, 1.0, "n13")    # the rejoin node
    assert program.route()[0] == "n13"             # search starts there
    assert program.route()[-1] == "n20"


def test_compile_on_edge_skips_orthogonal_hop():
    d = make_dispatcher()
    task = Task(id="t10", node="n20")
    # parked mid-edge on the n22–n12 column: on an edge already, just drive
    # along it to the nearer endpoint
    program = d._compile(task, "r1", "n22", heading=0.0, position=(2.5, 3.1))
    ops = [(p.op, p.deg, p.meters, p.node) for p in program.parts]
    assert ops[0] == ("rotate", 90.0, None, None)  # north, along the edge
    assert ops[1] == ("move", None, 1.0, "n12")
    assert program.route()[0] == "n12"


def test_compile_offroad_avoids_busy_entry():
    d = make_dispatcher()
    add_robot(d, "r2", "n13")  # sits on the would-be entry node
    program = d._compile(Task(id="t11", node="n20"), "r1", "n22",
                         heading=0.0, position=(3.1, 3.4))
    assert program.route()[0] == "n23"  # other endpoint of the same edge


def test_compile_offroad_all_entries_blocked():
    d = make_dispatcher()
    for n in d.map.nodes:
        add_robot(d, f"b{n.id}", n.id)
    with pytest.raises(PathNotFound):
        d._compile(Task(id="t12", node="n20"), "r1", "n22",
                   heading=0.0, position=(3.1, 3.4))


def test_compile_at_node_position_changes_nothing():
    d = make_dispatcher()
    task = Task(id="t13", node="n12")
    plain = d._compile(task, "r1", "n22", heading=0.0)
    near = d._compile(task, "r1", "n22", heading=0.0, position=(2.6, 2.4))
    assert near.parts == plain.parts  # within AT_NODE: the old behaviour


def test_offroad_program_drives_orthogonally_then_route():
    d = make_dispatcher()
    program = d._compile(Task(id="t14", node="n20"), "r1", "n22",
                         heading=0.0, position=(3.1, 3.4))
    world = PhysicalWorld(d.map.bounds)
    states = []
    body = world.add_body(Body(3.1, 3.4))  # offroad, facing east

    def sink(st):
        states.append(st)
        if st.gated:  # test dispatcher: confirm every held node instantly
            agent.on_confirm(st.last_node_id)

    agent = RobotAgent("r1", body, d.map, sink)
    agent.set_last_known_node("n22")
    agent.receive_program("r1", program)
    for _ in range(int(45 / TICK)):  # auto-confirm every held node
        world.step(TICK)
        agent.tick(TICK)
        if agent.last_node_id == "n20":
            break
    assert agent.last_node_id == "n20"
    landed = min(math.hypot(s.agv_position.x - 3.5, s.agv_position.y - 3.4)
                 for s in states if s.agv_position)
    assert landed < 0.2  # the drive passed through the orthogonal landing point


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


def test_unaccepted_task_requeues_after_grace(monkeypatch):
    """A task the robot never echoed (lost program publish) used to zombie
    the robot — 'idle' in the UI, never assignable again. Past the grace
    it requeues and the robot is back in the fleet."""
    d = make_dispatcher()
    add_robot(d, "r1", "n22")
    t = d.submit_task("n00")
    assert t.status == "active"
    report(d, "r1")  # idle blip inside the grace: the pending task is kept
    assert t.status == "active" and d.map.robots["r1"].task_id == t.id
    real_assign, now = d._assign, time.monotonic()
    monkeypatch.setattr("server.dispatcher.time.monotonic",
                        lambda: now + ACCEPT_GRACE + 0.5)
    monkeypatch.setattr(d, "_assign", lambda: None)  # observe the requeue itself
    report(d, "r1")  # still no echo: grace expired
    assert t.status == "queued" and t.assigned_to is None
    robot = d.map.robots["r1"]
    assert robot.task_id is None and robot.idle()  # zombie cured
    monkeypatch.setattr(d, "_assign", real_assign)
    report(d, "r1")  # next tick: the freed robot re-takes the task
    assert t.status == "active" and t.assigned_to == "r1"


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


def test_blocked_first_robot_does_not_starve_queue():
    """The live-site bug: the first-idle-by-serial robot wedged behind busy
    traffic used to park every task for the whole round — the next robot
    must still take the first task IT can route in the same tick."""
    d = make_dispatcher()
    add_robot(d, "a-trapped", "n26")   # sorts first; its only exit is n25
    add_robot(d, "b-holder", "n25")
    add_robot(d, "c-free", "n22")
    keep = d.goto("b-holder", "n15")   # busy: holds the only gateway
    t = d.submit_task("n00")           # west corner: unreachable for a-trapped
    assert t.status == "active" and t.assigned_to == "c-free"
    assert keep.status == "active"     # the holder kept its own order
    assert d.map.robots["a-trapped"].task_id is None  # waits, nothing stolen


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


def test_remove_robot_cancels_its_inflight_task_any_slot():
    """The live-site ghost: with several concurrent tasks only the latest
    used to be cancelled on removal — every other robot left an orphaned
    'active' task behind."""
    d = make_dispatcher()
    add_robot(d, "r1", "n22")
    add_robot(d, "r2", "n26")
    t1 = d.submit_task("n00")
    report(d, "r1", program_id=t1.id)
    t2 = d.submit_task("n36")  # activated last -> holds the display slot
    report(d, "r2", program_id=t2.id)
    assert d._active_task_id == t2.id
    assert d.remove_robot("r1") is True
    assert t1.status == "cancelled"  # used to stay 'active' forever
    assert t2.status == "active"     # the surviving robot's task untouched


def _echo_publish(monkeypatch, d):
    """publish_program echoes the way a real robot does — synchronously,
    reentering _on_state before the caller finishes."""
    def echo(self, program):
        robot = d.map.robots.get(self.serial)
        if robot is None:
            return  # already removed from the fleet: dead wire
        d._on_state(self.serial, robot.state.model_copy(
            update={"program_id": program.program_id, "gated": False,
                    "part_index": 0}))
    monkeypatch.setattr(MqttTransport, "publish_program", echo)


def test_remove_robot_reentrant_echo_assigns_no_ghost(monkeypatch):
    """The live-site ghost task: the cancel echo published during removal
    reenters _on_state while the robot is still in the fleet — _assign must
    not hand the dying robot a fresh task."""
    d = make_dispatcher()
    add_robot(d, "r1", "n22")
    add_robot(d, "r2", "n26")
    t1 = d.submit_task("n00")
    report(d, "r1", program_id=t1.id)
    t2 = d.submit_task("n01")  # queued while r1 is removed
    _echo_publish(monkeypatch, d)
    assert d.remove_robot("r1") is True
    assert d.serials() == ["r2"]
    assert t1.status == "cancelled"
    assert t2.status == "queued" and t2.assigned_to is None  # no ghost
    report(d, "r2")  # the survivor takes over instead
    assert t2.status == "active" and t2.assigned_to == "r2"


def test_cancel_robot_settles_task_cancelled(monkeypatch):
    d = make_dispatcher()
    add_robot(d, "r1", "n22")
    t = d.submit_task("n00")
    report(d, "r1", program_id=t.id)
    _echo_publish(monkeypatch, d)
    assert d.cancel_robot("r1") is True
    assert t.status == "cancelled"  # operator cancel, not a silent 'done'
    assert d.map.robots["r1"].idle()  # back in the pool


def test_duplicate_serial_rejected():
    d = make_dispatcher()
    d.register("r1", "n22")
    with pytest.raises(ValueError):
        d.register("r1", "n26")


def test_compile_stay_on_node_is_one_second_wait():
    d = make_dispatcher()
    task = Task(id="t9", node="n22", action="grab", duration=2.0)  # goal == start
    program = d._compile(task, "r1", "n22", heading=0.0)
    assert [(p.op, p.seconds) for p in program.parts] == [("wait", 1.0), ("grab", 2.0)]


def test_spawn_event_targets_free_nodes():
    d = make_dispatcher()
    add_robot(d, "r1", "n22")  # an idle robot occupies its node
    t = d.spawn_random_event()
    assert t.node != "n22"
    assert d.spawn_random_event("n33").node == "n33"  # directed spawn on a node


def test_goto_direct_order():
    d = make_dispatcher()
    add_robot(d, "r1", "n22")
    t = d.goto("r1", "n24")
    assert t.status == "active" and t.assigned_to == "r1"
    assert d.map.robots["r1"].program.route() == ["n23", "n24"]
    with pytest.raises(ValueError, match="busy"):
        d.goto("r1", "n00")  # already has the direct order
    with pytest.raises(ValueError, match="no such robot"):
        d.goto("ghost", "n00")


def test_goto_gives_way_over_idle_blocker():
    d = make_dispatcher()
    add_robot(d, "r2", "n22")
    add_robot(d, "r3", "n25")     # idle blocker on the only gateway
    queued = d.goto("r2", "n26")
    assert queued.status == "queued"  # not an error: the path is clearable
    assert queued.preferred == "r2"   # the order keeps its robot
    r3 = d.map.robots["r3"]
    assert r3.task_id is not None     # ...because the blocker was ordered aside
    moved = r3.program.route()[0]
    assert moved in ("n15", "n35")    # one hop, away from r2 (n26 is the goal)
    report(d, "r3", node_id=moved)    # blocker off the gateway
    report(d, "r2")                   # any state retriggers assignment
    assert queued.status == "active"
    assert d.map.robots["r2"].program.route()[-1] == "n26"


def test_queued_goto_is_never_stolen_by_another_robot():
    """The reported bug: tiger's directed order was taken by an idle
    bystander after the blocker gave way."""
    d = make_dispatcher()
    add_robot(d, "a-bystander", "n22")  # sorts first, idle: the would-be thief
    add_robot(d, "b-tiger", "n35")      # the requester
    add_robot(d, "c-blocker", "n25")    # idle blocker on the only gateway
    queued = d.goto("b-tiger", "n26")
    assert queued.status == "queued" and queued.preferred == "b-tiger"
    moved = d.map.robots["c-blocker"].program.route()[0]
    report(d, "c-blocker", node_id=moved)  # gateway cleared
    report(d, "a-bystander")               # bystander's state triggers _assign
    assert queued.status == "active" and queued.assigned_to == "b-tiger"
    assert d.map.robots["a-bystander"].task_id is None  # never the thief


def test_preferred_task_waits_for_its_busy_robot():
    d = make_dispatcher()
    add_robot(d, "r1", "n22")
    add_robot(d, "r2", "n36")   # requester, parked on the far arm
    t_busy = d.submit_task("n00")  # r1 takes it (r2 also idle; r1 sorts first)
    assert t_busy.assigned_to == "r1"
    directed = Task(node="n01", seq=99, preferred="r1")  # r1's directed order
    d.journal[directed.id] = directed
    report(d, "r2")  # trigger: r1 busy, r2 idle — but the order is r1's
    assert directed.status == "queued"
    assert d.map.robots["r2"].task_id is None  # nobody steals it
    report(d, "r1", program_id=t_busy.id)          # acceptance
    report(d, "r1", program_id="", node_id="n00")  # r1 finishes: frees
    report(d, "r2")
    assert directed.status == "active" and directed.assigned_to == "r1"


def test_remove_robot_cancels_its_queued_directed_orders():
    d = make_dispatcher()
    add_robot(d, "r2", "n22")
    add_robot(d, "r3", "n25")
    queued = d.goto("r2", "n26")  # blocked: queued with preferred=r2
    assert queued.status == "queued"
    assert d.remove_robot("r2") is True
    assert queued.status == "cancelled"


def test_goto_blocked_by_busy_robot_raises():
    d = make_dispatcher()
    add_robot(d, "r1", "n22")
    add_robot(d, "r2", "n25")
    d.goto("r2", "n15")           # r2 is busy holding the gateway
    with pytest.raises(PathNotFound):
        d.goto("r1", "n26")       # no idle blocker can clear it -> 409


def test_goto_gives_way_past_stuck_blocker_via_detour():
    # the incident: a stuck robot on the direct route, an idle robot
    # holding the only detour — the order must queue + give way, not 409
    d = make_dispatcher()
    add_robot(d, "r1", "n10")
    add_robot(d, "r2", "n20")
    add_robot(d, "r3", "n01")
    d.set_stuck("r2", True)
    t = d.goto("r1", "n30")
    assert t.status == "queued" and t.preferred == "r1"
    r2, r3 = d.map.robots["r2"], d.map.robots["r3"]
    assert r2.task_id is None  # stuck robots are never ordered aside
    assert r3.task_id is not None  # the detour blocker gives way...
    assert r3.program.route() == ["n02"]  # ...one hop aside, off the corridor
    report(d, "r3", node_id="n02")  # give-way done: corridor free
    report(d, "r1")  # any state retriggers assignment
    assert t.status == "active" and t.assigned_to == "r1"
    assert "n20" not in d.map.robots["r1"].program.route()


def test_blocked_path_sends_idle_blocker_away():
    d = make_dispatcher()
    add_robot(d, "r1", "n22")
    add_robot(d, "r2", "n25")  # idle on the only gateway to n26
    t = d.submit_task("n26")
    assert t.status == "queued"  # blocked: requeued
    r2 = d.map.robots["r2"]
    assert r2.task_id is not None  # ...but the blocker got a direct order
    moved = r2.program.route()
    assert len(moved) == 1 and moved[0] in ("n15", "n35")  # one hop, AWAY from r1
    assert moved[0] != "n26"  # never onto the requester's goal
    report(d, "r2", node_id=moved[0])  # give-way done, gateway free
    report(d, "r1")           # any state retriggers assignment
    assert t.status == "active"


def test_busy_blocker_keeps_its_own_task():
    d = make_dispatcher()
    add_robot(d, "r1", "n22")
    add_robot(d, "r2", "n25")
    keep = d.goto("r2", "n15")  # r2 is busy holding the gateway
    t = d.submit_task("n26")
    assert t.status == "queued"
    assert d.map.robots["r2"].task_id == keep.id  # not sent away


def test_only_nearest_idle_blocker_moves():
    d = make_dispatcher()
    add_robot(d, "r1", "n22")
    add_robot(d, "r2", "n24")  # nearer to r1
    add_robot(d, "r3", "n25")  # farther, also on the only path
    t = d.submit_task("n26")
    assert d.map.robots["r2"].task_id is not None  # nearest blocker moved aside
    assert d.map.robots["r2"].program.route()[0] in ("n14", "n34")  # away hop
    # the robot already standing next to the goal takes the task itself
    assert t.status == "active" and t.assigned_to == "r3"


def test_gated_robot_confirmed_when_next_hop_free(monkeypatch):
    d = make_dispatcher()
    add_robot(d, "r1", "n22")
    t = d.submit_task("n24")
    report(d, "r1", program_id=t.id)
    confirms: list[str] = []
    monkeypatch.setattr(MqttTransport, "publish_confirm",
                        lambda self, node: confirms.append(node))
    report(d, "r1", program_id=t.id, node_id="n23", gated=True, part_index=1)
    assert confirms == ["n23"]  # next hop n24 is free -> departure released


def test_gated_robot_rerouted_around_new_occupation(monkeypatch):
    d = make_dispatcher()
    add_robot(d, "r1", "n22")
    t = d.submit_task("n24")           # r1 assigned n22 -> n23 -> n24
    report(d, "r1", program_id=t.id)
    add_robot(d, "r2", "n23")          # r2 occupies the route AFTER assignment
    confirms: list[str] = []
    flashed = []
    monkeypatch.setattr(MqttTransport, "publish_confirm",
                        lambda self, node: confirms.append(node))
    monkeypatch.setattr(MqttTransport, "publish_program",
                        lambda self, p: flashed.append(p))
    report(d, "r1", program_id=t.id, node_id="n22", gated=True)  # gated at start
    assert flashed and not confirms
    assert flashed[0].route() != ["n23", "n24"]  # detoured around r2...
    assert flashed[0].route()[-1] == "n24"       # ...to the same goal
    assert t.status == "active" and d.map.robots["r1"].task_id == t.id


def test_gated_robot_holds_until_gateway_frees(monkeypatch):
    d = make_dispatcher()
    add_robot(d, "r1", "n22")
    t = d.submit_task("n26")           # n26 is reachable only through n25
    report(d, "r1", program_id=t.id)
    add_robot(d, "r2", "n25")
    d.goto("r2", "n15")                # r2 is busy holding the gateway
    confirms: list[str] = []
    flashed = []
    monkeypatch.setattr(MqttTransport, "publish_confirm",
                        lambda self, node: confirms.append(node))
    monkeypatch.setattr(MqttTransport, "publish_program",
                        lambda self, p: flashed.append(p))
    report(d, "r1", program_id=t.id, node_id="n24", gated=True, part_index=2)
    assert not confirms and not flashed  # holds (a busy blocker is never sent away)
    report(d, "r2", program_id="", node_id="n15")  # gateway freed
    report(d, "r1", program_id=t.id, node_id="n24", gated=True, part_index=2)
    assert confirms == ["n24"] and not flashed  # original route confirmed


def test_gated_hold_too_long_requeues_task(monkeypatch):
    """Stuck watchdog: gated on the same blocked hop past HOLD_GRACE the
    task requeues (deadlock escape) instead of holding forever."""
    d = make_dispatcher()
    add_robot(d, "r1", "n22")
    t = d.submit_task("n26")           # n26 is reachable only through n25
    report(d, "r1", program_id=t.id)
    add_robot(d, "r2", "n25")
    d.goto("r2", "n15")                # r2 is busy holding the gateway
    report(d, "r1", program_id=t.id, node_id="n24", gated=True, part_index=2)
    assert t.status == "active"        # holding, inside the grace
    now = time.monotonic()
    monkeypatch.setattr("server.dispatcher.time.monotonic",
                        lambda: now + HOLD_GRACE + 1.0)
    cancels = []
    monkeypatch.setattr(MqttTransport, "publish_program",
                        lambda self, p: cancels.append(p))
    report(d, "r1", program_id=t.id, node_id="n24", gated=True, part_index=2)
    assert t.status == "queued"        # escaped: the task is back in the pool
    assert d.map.robots["r1"].task_id is None
    assert cancels and cancels[0].program_id == ""  # robot's program cancelled
    report(d, "r2", program_id="", node_id="n15")  # gateway freed -> redispatch
    assert t.status == "active"


def test_gated_hold_clears_idle_blocker(monkeypatch):
    d = make_dispatcher()
    add_robot(d, "r1", "n22")
    t = d.submit_task("n26")
    report(d, "r1", program_id=t.id)
    add_robot(d, "r3", "n25")          # idle blocker appears on the route
    confirms: list[str] = []
    flashed = []
    monkeypatch.setattr(MqttTransport, "publish_confirm",
                        lambda self, node: confirms.append(node))
    monkeypatch.setattr(MqttTransport, "publish_program",
                        lambda self, p: flashed.append(p))
    report(d, "r1", program_id=t.id, node_id="n24", gated=True, part_index=2)
    assert confirms == []              # r1 still holds...
    assert flashed and flashed[0].serial_number == "r3"  # ...while r3 is sent away
    assert d.map.robots["r3"].task_id is not None


def test_gated_robot_at_goal_dwell_ignored(monkeypatch):
    d = make_dispatcher()
    add_robot(d, "r1", "n22")
    t = d.submit_task("n23", action="grab", duration=2.0)
    report(d, "r1", program_id=t.id)
    confirms: list[str] = []
    monkeypatch.setattr(MqttTransport, "publish_confirm",
                        lambda self, node: confirms.append(node))
    report(d, "r1", program_id=t.id, node_id="n23", gated=True,
            part_index=1)  # arrived, dwelling
    assert confirms == []  # no next move: nothing to gate


# --- manual (WASD) control -------------------------------------------------
def test_take_control_idle_only_and_freezes_robot(monkeypatch):
    sent = []
    monkeypatch.setattr(MqttTransport, "publish_control",
                        lambda self, c: sent.append(c))
    d = make_dispatcher()
    add_robot(d, "r1", "n22")
    t = d.submit_task("n00")
    report(d, "r1", program_id=t.id)
    with pytest.raises(ValueError, match="busy"):  # busy robot: keep the task
        d.take_control("r1")
    assert t.status == "active" and d.map.robots["r1"].task_id == t.id
    report(d, "r1", program_id="", node_id="n00")  # finished -> idle
    d.take_control("r1")
    robot = d.map.robots["r1"]
    assert sent and sent[0].manual is True
    assert robot.manual and not robot.idle() and robot.status == "control"
    assert robot.task_id is None and robot.program is None
    with pytest.raises(ValueError, match="busy"):
        d.take_control("r1")  # already controlled (manual -> not idle): 2nd operator out
    t2 = d.submit_task("n01")  # a controlled robot never picks up work
    assert t2.status == "queued" and d.snapshot()["activeTask"] is None
    row = next(r for r in d.snapshot()["robots"] if r["serial"] == "r1")
    assert row["status"] == "control"
    d.release_control("r1")
    assert sent[-1].manual is False and not robot.manual
    report(d, "r1")  # idle again: the queued task activates
    assert t2.status == "active"


def test_take_control_unknown_robot():
    d = make_dispatcher()
    with pytest.raises(ValueError, match="no such robot"):
        d.take_control("ghost")


def test_controlled_robot_is_obstacle_traffic_avoids(monkeypatch):
    d = make_dispatcher()
    add_robot(d, "blocker", "n12")  # on the direct way north
    add_robot(d, "r1", "n22")
    d.take_control("blocker")
    with pytest.raises(ValueError, match="busy"):
        d.goto("blocker", "n22")  # stuck-like: dispatch cannot order it
    t = d.goto("r1", "n02")  # routed around the controlled obstacle
    assert t.status == "active"
    route = d.map.robots["r1"].program.route()
    assert "n12" not in route


def test_controlled_robot_never_ordered_aside(monkeypatch):
    d = make_dispatcher()
    add_robot(d, "blocker", "n22")
    add_robot(d, "r1", "n26")
    d.take_control("blocker")
    orders = []
    monkeypatch.setattr(MqttTransport, "publish_program",
                        lambda self, p: orders.append(self.serial))
    with pytest.raises(PathNotFound):
        d.goto("r1", "n22")  # give-way finds no idle blocker to clear
    assert "blocker" not in orders


# --- stuck (operator-flagged jam) ---------------------------------------------
def test_stuck_idle_only_and_freezes_robot():
    d = make_dispatcher()
    add_robot(d, "r1", "n22")
    t = d.submit_task("n00")
    report(d, "r1", program_id=t.id)
    with pytest.raises(ValueError, match="busy"):  # busy robot: keep the task
        d.set_stuck("r1", True)
    assert not d.map.robots["r1"].stuck and t.status == "active"
    report(d, "r1", program_id="", node_id="n00")  # finished -> idle
    d.set_stuck("r1", True)
    robot = d.map.robots["r1"]
    assert robot.stuck and not robot.idle() and robot.status == "stuck"
    t2 = d.submit_task("n01")  # a stuck robot never picks up work
    assert t2.status == "queued" and d.snapshot()["activeTask"] is None
    row = next(r for r in d.snapshot()["robots"] if r["serial"] == "r1")
    assert row["status"] == "stuck" and row["stuck"] is True
    d.set_stuck("r1", False)  # unstuck: no conditions at all
    assert robot.idle()
    report(d, "r1")  # idle again: the queued task activates
    assert t2.status == "active"


def test_set_stuck_unknown_robot():
    d = make_dispatcher()
    with pytest.raises(ValueError, match="no such robot"):
        d.set_stuck("ghost", True)


def test_stuck_robot_is_obstacle_traffic_avoids():
    d = make_dispatcher()
    add_robot(d, "blocker", "n12")  # on the direct way north
    add_robot(d, "r1", "n22")
    d.set_stuck("blocker", True)
    with pytest.raises(ValueError, match="busy"):
        d.goto("blocker", "n22")  # stuck-like: dispatch cannot order it
    t = d.goto("r1", "n02")  # routed around the stuck obstacle
    assert t.status == "active"
    assert "n12" not in d.map.robots["r1"].program.route()


def test_stuck_robot_never_ordered_aside(monkeypatch):
    d = make_dispatcher()
    add_robot(d, "blocker", "n22")
    add_robot(d, "r1", "n26")
    d.set_stuck("blocker", True)
    orders = []
    monkeypatch.setattr(MqttTransport, "publish_program",
                        lambda self, p: orders.append(self.serial))
    with pytest.raises(PathNotFound):
        d.goto("r1", "n22")  # give-way finds no idle blocker to clear
    assert "blocker" not in orders


# --- say (QoS 0 speech bubble) -------------------------------------------------
def test_say_publishes_and_unknown_robot_raises(monkeypatch):
    sent = []
    monkeypatch.setattr(MqttTransport, "publish_say",
                        lambda self, s: sent.append((self.serial, s.text)))
    d = make_dispatcher()
    add_robot(d, "r1", "n22")
    d.say("r1", "i am fine")
    assert sent == [("r1", "i am fine")]
    with pytest.raises(ValueError, match="no such robot"):
        d.say("ghost", "anyone?")
