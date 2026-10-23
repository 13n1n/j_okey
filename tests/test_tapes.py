"""TapeStore: prefill, filesystem rules, recorder selection and the fetch/
swap choreography on the archive map (10 shelves x 5 tapes, 3 recorders).
Robots are fed by hand (the conftest way): publish_program is a no-op, so
tasks complete through explicit _on_state completion reports."""
import time
import uuid

from lib.models import MapGraph
from lib.rpc import AgvPosition, State
from server.dispatcher import Dispatcher
from server.tapes import FILES_PER_TAPE, FILE_MAX_CHARS, PATH_MAX_CHARS, TapeStore

MAP = MapGraph.load("map/archive.json")  # read-only lookups (coords, nodes)


def make_dispatcher() -> Dispatcher:
    # fresh map per test: the fleet lives on it (map.robots)
    return Dispatcher(f"test-{uuid.uuid4().hex[:6]}",
                      map_graph=MapGraph.load("map/archive.json"))


def add_robot(d: Dispatcher, serial: str, node_id: str) -> None:
    node = MAP.node(node_id)
    d.register(serial, node_id)
    d._on_state(serial, State(serial_number=serial, last_node_id=node_id,
                              agv_position=AgvPosition(x=node.x, y=node.y,
                                                       theta=0.0)))


def finish(d: Dispatcher, serial: str, task) -> None:
    """The robot drove the task's program to its end at the task node."""
    node = MAP.node(task.node)
    robot = d.map.robots[serial]
    robot.apply(State(serial_number=serial, program_id=task.id,
                      last_node_id=task.node,
                      agv_position=AgvPosition(x=node.x, y=node.y, theta=0.0)))
    d._on_state(serial, State(serial_number=serial, program_id="",
                              last_node_id=task.node,
                              agv_position=AgvPosition(x=node.x, y=node.y,
                                                       theta=0.0)))


def drive(d: Dispatcher, serial: str = "r1") -> list:
    """Complete every queued/active mission task in order; returns them."""
    done = []
    robot = d.map.robots[serial]
    while True:
        tasks = [t for t in d.journal.values()
                 if t.status in ("queued", "active")]
        if not tasks:
            return done
        t = tasks[0]
        t.status = t.status if t.status == "active" else "active"
        t.assigned_to = serial
        robot.task_id = t.id
        robot.assigned_at = time.monotonic()  # as _activate would stamp it
        finish(d, serial, t)
        done.append(t)


# --- prefill ---------------------------------------------------------------
def test_no_tapes_on_plain_maps():
    d = Dispatcher(f"test-{uuid.uuid4().hex[:6]}",
                   map_graph=MapGraph.load("map/normal.json"))
    assert d.tapes is None and d.console is None
    assert d.snapshot()["tapes"] is None


def test_prefill_shape():
    d = make_dispatcher()
    store = d.tapes
    assert len(store.tapes) == 50  # 10 shelves x 5 slots
    assert sorted(t.id for t in store.tapes.values()) == \
        [f"T{n:02d}" for n in range(1, 51)]
    # every tape starts on its shelf slot
    assert all(t.loc[0] == "shelf" for t in store.tapes.values())
    snap = store.snapshot()
    assert all(all(slots) for slots in snap["shelves"].values())
    assert snap["recorders"] == {"n10": None, "n20": None, "n30": None}
    rows = store.listing()
    dirs = {p.rsplit("/", 1)[0] for p, *_ in rows}
    assert dirs >= {"/docs", "/jokes", "/discovery"}  # the md tree mirrors
    assert sum(p.startswith("/docs/") for p, *_ in rows) >= 4
    assert sum(p.startswith("/jokes/") for p, *_ in rows) == 10
    assert sum(p.startswith("/discovery/") for p, *_ in rows) == 10
    assert all(len(t.files) <= FILES_PER_TAPE for t in store.tapes.values())
    assert all(len(p) <= PATH_MAX_CHARS and len(c) <= FILE_MAX_CHARS
               for t in store.tapes.values()
               for p, c in t.files.items())
    # docs mirror the repo md tree dynamically (README is there, verbatim)
    tape = store.tape_of("/docs/README.md")
    assert tape.files["/docs/README.md"].startswith("# j_okey")


# --- filesystem rules ---------------------------------------------------------
def test_write_limits_and_relocate():
    d = make_dispatcher()
    store = d.tapes
    tape = next(t for t in store.tapes.values()
                if len(t.files) < FILES_PER_TAPE)  # prefill is random
    assert store.check_path("no-slash") is not None
    assert store.check_path("/x" * 100) is not None  # > 128 chars
    assert store.write(tape, "/big", "x" * (FILE_MAX_CHARS + 1)) is not None
    assert store.write(tape, "/ok", "hello") is None
    # relocate: writing an existing path elsewhere removes the old copy
    other = next(t for t in store.tapes.values()
                 if t is not tape and len(t.files) < FILES_PER_TAPE)
    assert store.write(other, "/ok", "moved") is None
    assert "/ok" not in tape.files and other.files["/ok"] == "moved"
    # a full tape refuses a new path (overwriting an existing one is fine)
    full = next(t for t in store.tapes.values() if t is not other)
    full.files = {f"/f{i}": "" for i in range(FILES_PER_TAPE)}
    assert store.write(full, "/new", "x") is not None
    assert store.write(full, "/f0", "over") is None


def test_append_within_limit():
    d = make_dispatcher()
    store = d.tapes
    tape = next(iter(store.tapes.values()))
    tape.files["/log"] = "x" * 10
    assert store.append(tape, "/log", "y" * 5) is None
    assert len(tape.files["/log"]) == 15
    too = "z" * FILE_MAX_CHARS
    assert store.append(tape, "/log", too) is not None
    assert len(tape.files["/log"]) == 15  # unchanged


def test_listing_table_widths():
    d = make_dispatcher()
    rows = d.tapes.listing()
    path, length, tape, node = rows[0]
    assert len(path) <= PATH_MAX_CHARS and len(tape) == 3
    assert node in {n.id for n in MAP.nodes}


# --- recorder selection ---------------------------------------------------------
def test_pick_recorder_oldest_unused():
    d = make_dispatcher()
    store = d.tapes
    assert store._pick_recorder() == "n10"  # never used sorts first
    store.tapes["T01"].at_recorder("n20")
    assert store._pick_recorder() == "n10"  # an empty one still wins
    for tape_id, rec in zip(("T01", "T02", "T03"), ("n10", "n20", "n30")):
        store.tapes[tape_id].at_recorder(rec)
    store.touch("n10")
    store.touch("n20")  # n30 used longest ago of the loaded three
    assert store._pick_recorder() == "n30"


def test_nearest_free_slot_bfs():
    d = make_dispatcher()
    store = d.tapes
    assert store._nearest_free_slot("n10") is None  # every slot holds a tape
    store.tapes["T01"].at_recorder("n10")  # n01 slot 0 (2 hops from n10)
    store.tapes["T26"].at_recorder("n20")  # n41 slot 0 (2 hops from n30)
    assert store._nearest_free_slot("n10") == ("n01", 0)
    assert store._nearest_free_slot("n30") == ("n41", 0)


# --- missions ---------------------------------------------------------------
def test_fetch_mission_moves_tape_into_recorder():
    d = make_dispatcher()
    add_robot(d, "r1", "n17")
    store = d.tapes
    tape = store.tape_of("/jokes/00.txt")
    shelf_node = tape.node
    events: list[str] = []
    mission = store.request_tape(tape, on_event=events.append)
    assert mission is not None
    tasks = drive(d)
    assert [(t.node, t.action) for t in tasks] == \
        [(shelf_node, "grab"), ("n10", "drop")]
    assert tape.loc == ("recorder", "n10")
    assert mission.done and not store._claims
    assert events == [f"fetching {tape.id} from {shelf_node} to recorder n10"]
    # a second request for the loaded tape is a no-op
    assert store.request_tape(tape) is None


def test_swap_mission_splits_and_parallelizes():
    d = make_dispatcher()
    add_robot(d, "r1", "n17")
    store = d.tapes
    # deterministic setup: every recorder loaded, n10 the longest-unused
    for tape_id, rec in zip(("T01", "T02", "T03"), ("n10", "n20", "n30")):
        store.tapes[tape_id].at_recorder(rec)
    store.touch("n20")
    store.touch("n30")
    tape = store.tapes["T04"]  # sits on shelf n01, slot 3

    mission = store.request_tape(tape)
    by_role = {role: d.journal[task_id]
               for task_id, role in mission.tasks.items()}
    # swap: grab at the recorder, drop at the nearest free shelf slot
    # (n01 slot 0, T01 just left it); fetch waits on the swap grab (the
    # recorder must be empty first)
    assert by_role["swap_grab"].node == "n10"
    assert by_role["swap_drop"].node == "n01"
    assert [r.id for r in by_role["swap_drop"].ref] == [by_role["swap_grab"].id]
    assert [r.id for r in by_role["fetch_grab"].ref] == [by_role["swap_grab"].id]
    assert [r.id for r in by_role["fetch_drop"].ref] == [by_role["fetch_grab"].id]

    # the split: once the old tape is grabbed, its drop and the new tape's
    # fetch are both routable (any robots may take them in parallel)
    finish(d, "r1", by_role["swap_grab"])
    assert store.tapes["T01"].loc == ("transit", "n01")
    ready = {t.id for t in d.journal.values()
             if t.status in ("queued", "active")}
    assert {by_role["swap_drop"].id, by_role["fetch_grab"].id} <= ready

    drive(d)
    assert store.tapes["T01"].loc == ("shelf", "n01", 0)
    assert tape.loc == ("recorder", "n10")
    assert mission.done


def test_mission_abort_on_cancelled_task():
    d = make_dispatcher()
    add_robot(d, "r1", "n17")
    store = d.tapes
    tape = store.tape_of("/jokes/00.txt")
    errors: list[str] = []
    mission = store.request_tape(tape)
    mission.on_error = errors.append
    for task in list(d.journal.values()):
        d.remove_queued(task.id)
    assert errors and errors[0].startswith("task ")
    assert mission.done and tape.loc[0] == "shelf"  # never moved


def test_console_snapshot_transit():
    d = make_dispatcher()
    store = d.tapes
    tape = store.tape_of("/jokes/00.txt")
    shelf_node, slot = tape.loc[1], tape.loc[2]
    assert store.snapshot()["shelves"][shelf_node][slot] is True
    tape.in_transit("n10")
    snap = store.snapshot()
    assert snap["transit"] == [tape.id]
    assert snap["shelves"][shelf_node][slot] is False


def test_store_survives_unrelated_task_done():
    d = make_dispatcher()
    add_robot(d, "r1", "n17")
    t = d.submit_task("n12", action="wait")
    finish(d, "r1", t)  # a non-mission task settling must be a no-op
    assert d.tapes.snapshot()["transit"] == []
