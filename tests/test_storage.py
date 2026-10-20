import pytest

from common.graph import WarehouseGraph
from orchestrator.storage import (CAPACITY, DOCS_MD, SHELF_SLOTS, Storage,
                                  StorageError, norm_path, tokenize)


def graph_of(types: dict = None):
    nodes = [{"id": "a", "x": 1, "y": 1, "type": "parking"},
             {"id": "b", "x": 3, "y": 1, "type": "path"},
             {"id": "c", "x": 5, "y": 1, "type": "path"},
             {"id": "s1", "x": 1, "y": 3, "type": "shelf"},
             {"id": "r1", "x": 5, "y": 3, "type": "recorder"}]
    if types:
        for n in nodes:
            n["type"] = types.get(n["id"], n["type"])
    return WarehouseGraph({"name": "tiny", "bounds": {"x0": 0, "y0": 0, "x1": 8, "y1": 6},
                           "nodes": nodes,
                           "edges": [["a", "b"], ["b", "c"], ["s1", "b"], ["r1", "c"]]})


@pytest.fixture
def storage():
    return Storage(graph_of(), seed=7)


def test_tokenize_quotes_join_spaces_and_newlines():
    assert tokenize('write "hello world  two" /docs/a') == \
        ["write", "hello world  two", "/docs/a"]
    assert tokenize("write 'multi\nline\n\ntext' /x") == ["write", "multi\nline\n\ntext", "/x"]
    assert tokenize("  read   /a  ") == ["read", "/a"]
    with pytest.raises(StorageError):
        tokenize('read "unterminated')


def test_norm_path_rules():
    assert norm_path("docs/a1") == "/docs/a1"
    assert norm_path("/A/b") == "/A/b"
    with pytest.raises(StorageError):
        norm_path("/bad path")
    with pytest.raises(StorageError):
        norm_path("/bad.dots")
    with pytest.raises(StorageError):
        norm_path("/x" * 100)
    with pytest.raises(StorageError):
        norm_path("")


def test_storage_init_shelves_tapes_prefill(storage):
    assert storage.storage_mode
    assert len(storage.shelves["s1"]) == SHELF_SLOTS
    assert len(storage.tapes) == SHELF_SLOTS
    files = storage.catalog()
    assert files and all(f["tape"].startswith("tape-") for f in files)
    assert all(80 <= f["size"] <= 1500 for f in files)
    assert all(set(f["path"][1:]) <= set("abcdefghijklmnopqrstuvwxyz0123456789/")
               for f in files)


def test_prefill_deterministic_with_seed():
    a = Storage(graph_of(), seed=42).catalog()
    b = Storage(graph_of(), seed=42).catalog()
    assert a == b
    assert Storage(graph_of(), seed=1).catalog() != Storage(graph_of(), seed=2).catalog()


def test_queue_mode_plain_files():
    s = Storage(graph_of(types={"s1": "path", "r1": "target"}), seed=1)
    assert not s.storage_mode
    plan = s.plan("write", "/ev/x", "hello")
    assert plan["missions"] == []  # missions are added by the director (deliver)
    s.apply("write", "/ev/x", "hello")
    assert s.catalog() == [{"path": "/ev/x", "size": 5, "tape": "-", "pos": "-"}]
    assert s.apply("read", "/ev/x") == ["hello"]
    s.apply("remove", "/ev/x")
    assert s.catalog() == []


def test_plan_first_read_needs_fetch(storage):
    target = storage.catalog()[0]["path"]
    tape = storage.catalog()[0]["tape"]
    plan = storage.plan("read", target)
    kinds = [(m["kind"], m["tape"]) for m in plan["missions"]]
    assert ("fetch", tape) in kinds
    assert plan["recorder"] == "r1"


def test_plan_generates_swap_when_other_tape_mounted(storage):
    # mount some tape manually, then request a different one
    other = storage.tapes["tape-00"]
    some_file = next(iter(storage.catalog()))
    other_tape = some_file["tape"]
    storage.take_from_shelf("tape-04")
    storage.mount("r1", "tape-04")
    plan = storage.plan("read", some_file["path"])
    kinds = [m["kind"] for m in plan["missions"]]
    assert kinds == ["return", "fetch"]  # swap: parallel orders


def test_plan_no_missions_when_already_mounted(storage):
    row = storage.catalog()[0]
    storage.take_from_shelf(row["tape"])
    storage.mount("r1", row["tape"])
    plan = storage.plan("read", row["path"])
    assert plan["missions"] == [] and plan["recorder"] == "r1"
    assert storage.apply("read", row["path"])


def test_capacity_and_no_split(storage):
    with pytest.raises(StorageError):
        storage.plan("write", "/big", "x" * (CAPACITY + 1))
    big = "x" * CAPACITY
    plan = storage.plan("write", "/fills", big)
    tape_id = plan["tape"]
    assert storage.tapes[tape_id].free() >= CAPACITY  # an empty tape was chosen
    # mount it, fill it completely
    storage.take_from_shelf(tape_id)
    storage.mount("r1", tape_id)
    storage.apply("write", "/fills", big, tape_id)
    row = next(r for r in storage.catalog() if r["path"] == "/fills")
    assert row["size"] == CAPACITY and row["tape"] == tape_id
    assert storage.tapes[tape_id].free() == 0
    # a new file must go to another tape, never split
    plan2 = storage.plan("write", "/more", "y")
    assert plan2["tape"] != tape_id
    with pytest.raises(StorageError):
        storage.plan("write", "/big2", "x" * (CAPACITY + 1))


def test_widest_tape_choice_and_overwrite(storage):
    row = storage.catalog()[0]
    tape = storage.tapes[row["tape"]]
    tape.files["/squat"] = "z" * 500  # share the tape with another file
    with pytest.raises(StorageError):
        storage.plan("write", row["path"], "y" * (CAPACITY - row["size"] + 1))
    storage.take_from_shelf(row["tape"])
    storage.mount("r1", row["tape"])
    lines = storage.apply("write", row["path"], "short text", row["tape"])
    assert lines == [f"wrote 10 symbols -> {row['path']}"]


def test_read_remove_missing_file(storage):
    with pytest.raises(StorageError):
        storage.plan("read", "/nope")
    with pytest.raises(StorageError):
        storage.plan("remove", "/nope")


def test_shelf_slot_limits(storage):
    from orchestrator.storage import Tape
    storage.take_from_shelf("tape-00")
    assert len(storage.shelves["s1"]) == SHELF_SLOTS - 1
    storage.drop_to_shelf("tape-00")  # home shelf kept the slot free
    assert len(storage.shelves["s1"]) == SHELF_SLOTS
    storage.tapes["extra"] = Tape("extra", "s1")  # every slot taken already
    with pytest.raises(StorageError):
        storage.drop_to_shelf("extra")


def test_mount_unmount_and_lru_recorder():
    g = graph_of()
    g.nodes["r2"] = {"id": "r2", "x": 5, "y": 5, "type": "recorder"}
    g.adj["r2"] = {"c"}
    g.adj["c"].add("r2")
    s = Storage(g, seed=3)
    s.take_from_shelf("tape-00")
    s.mount("r1", "tape-00")
    assert s.recorders["r1"] == "tape-00"
    with pytest.raises(StorageError):
        s.mount("r1", "tape-01")
    assert s.unmount("r1") == "tape-00"
    with pytest.raises(StorageError):
        s.unmount("r1")


def test_recorder_lru_oldest_used_wins():
    g = graph_of()
    for i, extra in enumerate(("r2", "r3")):
        g.nodes[extra] = {"id": extra, "x": 5, "y": 5 + i, "type": "recorder"}
        g.adj[extra] = {"c"}
        g.adj["c"].add(extra)
    s = Storage(g, seed=5)
    assert s.pick_recorder() == "r1"          # never used first
    for i, tape in enumerate(["tape-00", "tape-01", "tape-02"]):
        rec = s.pick_recorder()
        s.take_from_shelf(tape)
        s.mount(rec, tape)
    assert s.recorders == {"r1": "tape-00", "r2": "tape-01", "r3": "tape-02"}
    # after r1 unmounts, the oldest-used free recorder (r1) is picked again
    assert s.unmount("r1") == "tape-00"
    assert s.pick_recorder({"r3"}) == "r1"    # r3 busy, r2 newer than r1


def test_docs_brief_and_ascii():
    assert len(DOCS_MD) < 1200
    assert all(ord(c) < 128 for c in DOCS_MD)
    assert "write" in DOCS_MD and "tape" in DOCS_MD.lower()
