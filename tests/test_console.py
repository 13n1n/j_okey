"""Console API on the archive map: command parsing (aliases, quotes), the
interactive write mode, and asynchronous read/write results that arrive
once the tape-fetching robots finish (fed by hand, the conftest way)."""
import re
import time

import pytest
from _pytest.monkeypatch import MonkeyPatch
from fastapi.testclient import TestClient

from lib.models import MapGraph
from lib.rpc import AgvPosition, State
from server.console import tokenize
from server.dispatcher import Dispatcher

from tests.conftest import install_fake_robots

SESSION = "test-session"


def dispatcher():
    import server.api as api_mod
    return Dispatcher(api_mod.MAP.name, map_graph=api_mod.MAP)


@pytest.fixture()
def client():
    with MonkeyPatch.context() as mp:
        app = install_fake_robots(mp)  # normal map...
        import server.api as api_mod
        mp.setattr(api_mod, "MAP", MapGraph.load("map/archive.json"))
        yield TestClient(app)  # ...rebound to archive for these routes


def feed(client, line, session=SESSION):
    return client.post("/api/console",
                       json={"session": session, "line": line}).json()


def poll(client, session=SESSION):
    return client.get(f"/api/console/{session}").json()


def add_robot(client, serial="r1"):
    import server.api as api_mod
    client.post("/api/robots", json={"serial": serial})
    d = dispatcher()
    robot = d.map.robots[serial]
    node = api_mod.MAP.node(robot.state.last_node_id)
    d._on_state(serial, State(serial_number=serial,
                              last_node_id=node.id,
                              agv_position=AgvPosition(x=node.x, y=node.y,
                                                       theta=0.0)))


def drive_to_completion():
    """Hand-feed the completion of every mission task (fake robots never
    drive; a real one reports program end over MQTT)."""
    import server.api as api_mod
    d = dispatcher()
    robot = d.map.robots["r1"]
    for _ in range(50):
        pending = [t for t in d.journal.values()
                   if t.status in ("queued", "active")]
        if not pending:
            return
        t = pending[0]
        t.status = "active"
        t.assigned_to = "r1"
        robot.task_id = t.id
        robot.assigned_at = time.monotonic()  # as _activate would stamp it
        node = api_mod.MAP.node(t.node)
        robot.apply(State(serial_number="r1", program_id=t.id,
                          last_node_id=t.node,
                          agv_position=AgvPosition(x=node.x, y=node.y,
                                                   theta=0.0)))
        d._on_state("r1", State(serial_number="r1", program_id="",
                                last_node_id=t.node,
                                agv_position=AgvPosition(x=node.x, y=node.y,
                                                         theta=0.0)))


# --- tokenizer ---------------------------------------------------------------
def test_tokenize_quotes():
    assert tokenize("read /a b") == ["read", "/a", "b"]
    assert tokenize('write /a "hello world"') == ["write", "/a", "hello world"]
    assert tokenize("write /a 'x y z'") == ["write", "/a", "x y z"]
    assert tokenize('write /a ""') == ["write", "/a", ""]
    assert tokenize("  spaced   out  ") == ["spaced", "out"]


# --- synchronous commands -------------------------------------------------------
def test_console_404_without_tapes():
    with MonkeyPatch.context() as mp:  # a normal-map app has no console
        plain = TestClient(install_fake_robots(mp))
        assert plain.post("/api/console",
                          json={"session": "s", "line": "list"}).status_code == 404
        assert plain.get("/api/console/s").status_code == 404


def test_list_aliases_and_errors(client):
    out = feed(client, "list")["output"]
    assert out[0].startswith("file") and len(out[0]) >= 129
    rows = [line.split() for line in out[1:]]
    assert len(rows) == 25  # 5 docs + 10 jokes + 10 discovery files
    assert any(r[0] == "/docs/README.md" for r in rows)
    for path, length, tape, node in rows:
        assert len(path) <= 128 and len(tape) == 3 and length.isdigit()
    assert feed(client, "ls")["output"] == out
    assert feed(client, "tree")["output"] == out
    assert feed(client, "list extra")["output"] == ["usage: list"]
    assert feed(client, "nope")["output"] == ["unknown command: nope"]
    assert feed(client, "read")["output"] == ["usage: read <path>"]
    assert feed(client, "read /missing")["output"] == ["no such file: /missing"]
    assert feed(client, "append /missing x")["output"] == \
        ["no such file: /missing"]
    assert feed(client, "write /a b c")["output"] == \
        ["usage: write <path> [content]"]


def test_write_with_quoted_argument(client):
    add_robot(client)
    assert feed(client, 'tee /fresh "one two three"')["output"] == []
    assert poll(client)["busy"] is True  # tape fetch in flight
    drive_to_completion()
    drained = poll(client)
    assert drained["busy"] is False
    assert re.match(r"wrote 13 chars to /fresh on tape T\d\d",
                    drained["output"][0])
    row = [l for l in feed(client, "list")["output"]
           if l.split() and l.split()[0] == "/fresh"][0]
    assert row.split()[1] == "13"
    # the tape is still loaded with room: the second write is synchronous
    assert re.match(r"wrote 1 chars to /fresh2 on tape T\d\d",
                    feed(client, "write /fresh2 'x'")["output"][0])


def test_write_interactive_mode(client):
    add_robot(client)
    r = feed(client, "write /notes")
    assert r["mode"] == "write" and "empty line" in r["output"][0]
    assert feed(client, "alpha")["mode"] == "write"
    assert feed(client, "beta")["mode"] == "write"
    r = feed(client, "")  # finalize: content = "alpha\nbeta\n"
    assert r["mode"] == "shell"
    drive_to_completion()
    drained = poll(client)["output"]
    assert any(l.startswith("wrote 11 chars to /notes") for l in drained)
    # the tape is loaded now: reading it back is immediate
    assert feed(client, "read /notes")["output"] == ["alpha", "beta"]


def test_write_interactive_cancel(client):
    feed(client, "write /notes")
    assert feed(client, "x")["mode"] == "write"
    r = feed(client, "\x03")  # Ctrl+C
    assert r["mode"] == "shell" and r["output"] == ["write cancelled"]
    assert feed(client, "read /notes")["output"] == ["no such file: /notes"]


def test_read_fetches_the_tape_first(client):
    add_robot(client)
    assert feed(client, "cat /docs/README.md")["output"] == []
    progress = poll(client)["output"]
    assert progress and progress[0].startswith("fetching T")  # mission queued
    drive_to_completion()
    out = poll(client)["output"]
    assert any(l.startswith("# j_okey") for l in out)
    # the tape is loaded: the second read is synchronous
    r = feed(client, "read /docs/README.md")
    assert r["output"][0].startswith("# j_okey")
    assert poll(client)["busy"] is False


def test_append_after_write(client):
    add_robot(client)
    feed(client, 'write /log "abc"')
    drive_to_completion()
    poll(client)
    assert feed(client, 'tea /log "def"')["output"] == \
        ["appended 3 chars to /log (6 total)"]  # tape loaded: synchronous
    assert feed(client, "read /log")["output"] == ["abcdef"]


def test_write_limits(client):
    long_path = "/" + "x" * 128
    assert "128" in feed(client, f"write {long_path} y")["output"][0]
    assert "16384" in feed(client, 'write /ok "' + "z" * 16385 + '"')["output"][0]
    assert feed(client, "write relative x")["output"] == \
        ["absolute path expected (starts with /)"]
