from lib.rpc import AgvPosition, State
from server.api import MAP
from server.dispatcher import Dispatcher


def dispatcher():
    return Dispatcher(MAP.name, map_graph=MAP)  # the routes' singleton


def test_index_served(client):
    r = client.get("/")
    assert r.status_code == 200
    assert "map-canvas" in r.text


def test_map(client):
    body = client.get("/api/map").json()
    assert len(body["nodes"]) == 31 and len(body["edges"]) == 38


def test_state_fleet_starts_empty(client):
    assert client.get("/api/state").json()["robots"] == []


def test_stats_lists_pods(client):
    client.post("/api/robots")
    rows = client.get("/api/stats").json()
    assert len(rows) == 1
    assert rows[0]["running"] is True
    assert rows[0]["cpuFreePct"] == 97.0
    assert rows[0]["uptime"].endswith("s")


def test_spawn_on_node(client):
    r = client.post("/api/events/spawn", json={"node": "n00"})
    assert r.status_code == 201 and r.json()["node"] == "n00"
    assert client.post("/api/events/spawn", json={"node": "nope"}).status_code == 422


def test_goto_direct_order(client):
    client.post("/api/robots")
    robot = client.get("/api/state").json()["robots"][0]
    r = client.post(f"/api/robots/{robot['serial']}/goto", json={"node": "n00"})
    assert r.status_code == 201 and r.json()["assigned_to"] == robot["serial"]
    goal = next(x for x in client.get("/api/state").json()["robots"]
                if x["serial"] == robot["serial"])
    assert goal["goal"] == "n00"
    assert client.post(f"/api/robots/{robot['serial']}/goto",
                       json={"node": "n01"}).status_code == 409  # busy
    assert client.post("/api/robots/ghost/goto", json={"node": "n00"}).status_code == 404
    assert client.post(f"/api/robots/{robot['serial']}/goto",
                       json={"node": "nope"}).status_code == 422


def test_goto_give_way_over_idle_blocker(client):
    client.post("/api/robots")
    client.post("/api/robots")
    snap = client.get("/api/state").json()["robots"]
    me, blocker = snap[0], snap[1]  # both idle on their parking nodes
    r = client.post(f"/api/robots/{me['serial']}/goto",
                    json={"node": blocker["lastNodeId"]})
    assert r.status_code == 201 and r.json()["status"] == "queued"
    after = client.get("/api/state").json()["robots"]
    moved = next(x for x in after if x["serial"] == blocker["serial"])
    assert moved["programId"] != "-"  # idle blocker was ordered aside


def test_shutdown_runs_graceful_cleanup():
    from _pytest.monkeypatch import MonkeyPatch
    from fastapi.testclient import TestClient

    from tests.conftest import FakeRobotFactory, install_fake_robots
    with MonkeyPatch.context() as mp:
        with TestClient(install_fake_robots(mp)):  # lifespan shutdown on exit
            pass
        assert FakeRobotFactory.cleaned


def test_add_robot_appear_and_remove(client):
    r = client.post("/api/robots")
    assert r.status_code == 201
    serial = r.json()["serial"]
    snap = client.get("/api/state").json()
    robot = next(x for x in snap["robots"] if x["serial"] == serial)
    assert robot["status"] == "idle"  # fake robot reports immediately

    assert client.delete(f"/api/robots/{serial}").status_code == 204
    assert serial not in [x["serial"] for x in client.get("/api/state").json()["robots"]]
    assert client.delete(f"/api/robots/{serial}").status_code == 404


def test_spawn_event_assigns(client):
    client.post("/api/robots")
    assert client.post("/api/events/spawn").status_code == 201
    snap = client.get("/api/state").json()
    robot = next(x for x in snap["robots"] if x["programId"] != "-")
    assert robot["status"] == "moving"
    # [own node] when the random goal happened to be the robot's node (1/31)
    assert robot["route"]


def test_task_submit_queue_delete(client):
    t = client.post("/api/tasks", json={
        "node": "n00", "action": "wait", "duration": 1.0, "priority": 1,
    }).json()
    assert t["status"] == "queued"  # no robot yet
    q = client.get("/api/queue").json()
    assert q[0]["id"] == t["id"]
    assert client.delete(f"/api/queue/{t['id']}").status_code == 204
    assert client.get("/api/queue").json() == []
    assert client.delete(f"/api/queue/{t['id']}").status_code == 404


def test_task_validation(client):
    assert client.post("/api/tasks", json={"node": "nope"}).status_code == 422
    assert client.post("/api/tasks", json={"node": "n00", "action": "dance"}).status_code == 422
    assert client.post("/api/tasks", json={"node": "n00", "ref": ["ghost"]}).status_code == 422


def test_task_with_dependency_chain(client):
    client.post("/api/robots")
    t1 = client.post("/api/tasks", json={"node": "n00"}).json()
    r = client.post("/api/tasks", json={"node": "n01", "ref": [t1["id"]]})
    assert r.status_code == 201
    assert r.json()["ref"][0]["id"] == t1["id"]


def test_cancel_program(client):
    client.post("/api/robots")
    client.post("/api/tasks", json={"node": "n00"})
    snap = client.get("/api/state").json()
    busy = next(x for x in snap["robots"] if x["programId"] != "-")
    assert client.post(f"/api/robots/{busy['serial']}/orders/cancel").status_code == 200
    snap = client.get("/api/state").json()
    assert all(x["programId"] == "-" for x in snap["robots"])  # cancel echoed
    assert client.post(f"/api/robots/{busy['serial']}/orders/cancel").status_code == 404


def test_robot_completion_finishes_task_via_api(client):
    client.post("/api/robots")
    t = client.post("/api/tasks", json={"node": "n00", "priority": 9}).json()
    robot = next(x for x in client.get("/api/state").json()["robots"]
                 if x["programId"] != "-")
    d = dispatcher()
    node = d.map.node("n00")
    d._on_state(robot["serial"], State(  # robot-side: program finished at the goal
        serial_number=robot["serial"], program_id="", last_node_id="n00",
        agv_position=AgvPosition(x=node.x, y=node.y, theta=0.0)))
    hist = {x["id"]: x for x in client.get("/api/tasks").json()}
    assert hist[t["id"]]["status"] == "done"
    snap = client.get("/api/state").json()
    assert all(x["status"] in ("idle", "offline") for x in snap["robots"])


# --- manual (WASD) control -------------------------------------------------
def test_manual_control_take_release_and_motion(client):
    client.post("/api/robots")
    serial = client.get("/api/state").json()["robots"][0]["serial"]
    assert client.post(f"/api/robots/{serial}/control",
                       json={"move": 1}).status_code == 409  # not under control
    assert client.post("/api/robots/ghost/control",
                       json={"manual": True}).status_code == 404
    assert client.post(f"/api/robots/{serial}/control",
                       json={"manual": True}).json() == {"manual": True}
    row = next(x for x in client.get("/api/state").json()["robots"]
               if x["serial"] == serial)
    assert row["status"] == "control"
    assert client.post(f"/api/robots/{serial}/control",
                       json={"manual": True}).status_code == 409  # 2nd operator out
    assert client.post(f"/api/robots/{serial}/control", json={"move": 1}).status_code == 200
    assert client.post(f"/api/robots/{serial}/control", json={"turn": 5}).status_code == 200
    assert client.post(f"/api/robots/{serial}/control", json={"move": 2}).status_code == 422
    assert client.post(f"/api/robots/{serial}/control", json={"turn": 90}).status_code == 422
    client.post(f"/api/robots/{serial}/control", json={"manual": False})
    row = next(x for x in client.get("/api/state").json()["robots"]
               if x["serial"] == serial)
    assert row["status"] in ("idle", "offline")


def test_take_control_busy_robot_409_keeps_task(client):
    client.post("/api/robots")
    t = client.post("/api/tasks", json={"node": "n00"}).json()
    busy = next(x for x in client.get("/api/state").json()["robots"]
                if x["programId"] != "-")
    assert client.post(f"/api/robots/{busy['serial']}/control",
                       json={"manual": True}).status_code == 409
    hist = {x["id"]: x for x in client.get("/api/tasks").json()}
    assert hist[t["id"]]["status"] == "active"  # the task survived


def test_controlled_robot_gets_no_new_work(client):
    client.post("/api/robots")
    serial = client.get("/api/state").json()["robots"][0]["serial"]
    client.post(f"/api/robots/{serial}/control", json={"manual": True})
    client.post("/api/tasks", json={"node": "n00"})
    snap = client.get("/api/state").json()
    assert all(x["programId"] == "-" for x in snap["robots"])
    assert snap["queuedTasks"] == 1


# --- map switching (soft reload) --------------------------------------------
def test_maps_endpoint_lists_shipped_maps(client):
    maps = client.get("/api/maps").json()
    assert {"normal", "hardcore", "archive"} <= set(maps)


def test_map_switch_soft_reloads_the_server(client):
    client.post("/api/robots")
    client.post("/api/tasks", json={"node": "n00"})
    assert len(client.get("/api/state").json()["robots"]) == 1
    r = client.post("/api/map", json={"name": "hardcore"})
    assert r.status_code == 200 and r.json()["name"] == "hardcore"
    assert client.get("/api/map").json()["name"] == "hardcore"
    assert len(client.get("/api/map").json()["nodes"]) == 20
    assert client.get("/api/state").json()["robots"] == []  # fleet swept
    assert client.get("/api/state").json()["queuedTasks"] == 0  # journal died
    assert client.get("/api/tasks").json() == []
    assert client.get("/api/stats").json() == []  # pods swept
    assert client.post("/api/map", json={"name": "nope"}).status_code == 422
    assert client.post("/api/map", json={"name": "../lib/rpc"}).status_code == 422
    assert client.post("/api/map", json={"name": "normal"}).json()["name"] == "normal"
    client.post("/api/robots")  # spawning works again on the fresh map
    assert len(client.get("/api/state").json()["robots"]) == 1


# --- stuck (operator-flagged jam) ---------------------------------------------
def test_stuck_roundtrip_idle_only(client):
    client.post("/api/robots")
    serial = client.get("/api/state").json()["robots"][0]["serial"]
    client.post("/api/tasks", json={"node": "n00"})
    busy = next(x for x in client.get("/api/state").json()["robots"]
                if x["serial"] == serial)
    assert client.post(f"/api/robots/{serial}/stuck",
                       json={"stuck": True}).status_code == 409  # busy: keep task
    d = dispatcher()  # free it the way a real robot would report
    node = d.map.node("n00")
    d._on_state(serial, State(serial_number=serial, program_id="",
                               last_node_id="n00",
                               agv_position=AgvPosition(x=node.x, y=node.y, theta=0.0)))
    assert client.post(f"/api/robots/{serial}/stuck",
                       json={"stuck": True}).json() == {"stuck": True}
    row = next(x for x in client.get("/api/state").json()["robots"]
               if x["serial"] == serial)
    assert row["status"] == "stuck" and row["stuck"] is True
    assert client.post(f"/api/robots/{serial}/stuck",
                       json={"stuck": False}).json() == {"stuck": False}
    row = next(x for x in client.get("/api/state").json()["robots"]
               if x["serial"] == serial)
    assert row["status"] == "idle"
    assert client.post("/api/robots/ghost/stuck",
                       json={"stuck": True}).status_code == 404


def test_stuck_robot_gets_no_new_work(client):
    client.post("/api/robots")
    serial = client.get("/api/state").json()["robots"][0]["serial"]
    client.post(f"/api/robots/{serial}/stuck", json={"stuck": True})
    client.post("/api/tasks", json={"node": "n00"})
    snap = client.get("/api/state").json()
    assert all(x["programId"] == "-" for x in snap["robots"])
    assert snap["queuedTasks"] == 1


# --- unstable link (iptables demo) ---------------------------------------------
def test_link_toggle_roundtrip(client):
    import server.api as api_mod
    fake = api_mod.LinkFlapper  # the fake the app actually runs with
    client.post("/api/robots")
    serial = client.get("/api/state").json()["robots"][0]["serial"]
    assert client.post(f"/api/robots/{serial}/link",
                       json={"unstable": True}).json() == {"unstable": True}
    assert fake.toggled == {serial: True}
    row = next(x for x in client.get("/api/state").json()["robots"]
               if x["serial"] == serial)
    assert row["unstable"] is True
    assert client.post(f"/api/robots/{serial}/link",
                       json={"unstable": False}).json() == {"unstable": False}
    assert client.post("/api/robots/ghost/link",
                       json={"unstable": True}).status_code == 404
    client.delete(f"/api/robots/{serial}")  # removal stops the flapper
    assert serial not in fake.toggled


# --- say (QoS 0 speech bubble) ----------------------------------------------------
def test_say_roundtrip_and_validation(client):
    client.post("/api/robots")
    serial = client.get("/api/state").json()["robots"][0]["serial"]
    assert client.post(f"/api/robots/{serial}/say",
                       json={"text": "hello"}).json() == {"said": "hello"}
    assert client.post(f"/api/robots/{serial}/say",
                       json={"text": ""}).status_code == 422
    assert client.post(f"/api/robots/{serial}/say",
                       json={"text": "x" * 101}).status_code == 422
    assert client.post("/api/robots/ghost/say",
                       json={"text": "hi"}).status_code == 404
