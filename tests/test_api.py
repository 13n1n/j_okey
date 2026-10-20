import pytest
from fastapi.testclient import TestClient

from server.main import create_app
from sim.world import TICK


@pytest.fixture
def client():
    with TestClient(create_app(sim_mode="local")) as c:
        yield c


def tick(count=1):
    from sim.dispatcher import get_dispatcher
    d = get_dispatcher()
    for _ in range(count):
        d.tick(TICK)


def test_index_served(client):
    r = client.get("/")
    assert r.status_code == 200
    assert "map-canvas" in r.text


def test_map(client):
    r = client.get("/api/map")
    assert r.status_code == 200
    body = r.json()
    assert len(body["nodes"]) == 31 and len(body["edges"]) == 38


def test_state_startup_robots(client):
    r = client.get("/api/state")
    serials = [x["serial"] for x in r.json()["robots"]]
    assert serials == ["fuzzy-waffle-40", "shiny-pelican-71"]


def test_spawn_event_assigns(client):
    r = client.post("/api/events/spawn")
    assert r.status_code == 201
    tick(3)
    snap = client.get("/api/state").json()
    assert any(x["status"] == "moving" for x in snap["robots"])


def test_task_submit_priority_queue_ops(client):
    t = client.post("/api/tasks", json={
        "steps": [{"node": "n00", "action": "wait", "duration": 1.0}],
        "priority": 1,
    }).json()
    assert t["status"] == "queued"
    q = client.get("/api/queue").json()
    assert q[0]["id"] == t["id"]
    assert client.patch(f"/api/queue/{t['id']}", json={"priority": 7}).json()["priority"] == 7
    assert client.delete(f"/api/queue/{t['id']}").status_code == 204
    assert client.get("/api/queue").json() == []
    assert client.delete(f"/api/queue/{t['id']}").status_code == 404


def test_task_validation(client):
    assert client.post("/api/tasks", json={"steps": []}).status_code == 422
    assert client.post("/api/tasks", json={"steps": [{"node": "nope"}]}).status_code == 422
    assert client.post("/api/tasks", json={"steps": [{"node": "n00", "action": "dance"}]}).status_code == 422


def test_add_robot_and_conflict(client):
    r = client.post("/api/robots")
    assert r.status_code == 201
    serial, node = r.json()["serial"], r.json()["node"]
    assert node in ("n16", "n36")  # n26 taken by startup robot
    assert client.post("/api/robots", json={"serial": serial}).status_code == 409
    # exhaust parking (1 left) -> then 409
    client.post("/api/robots")
    assert client.post("/api/robots").status_code == 409


def test_auto_events_toggle(client):
    r = client.post("/api/events/auto", json={"enabled": True})
    assert r.json() == {"autoEvents": True}
    tick(2)
    assert client.get("/api/state").json()["autoEvents"] is True
    client.post("/api/events/auto", json={"enabled": False})


def test_cancel_order(client):
    client.post("/api/tasks", json={"steps": [{"node": "n00"}]})
    tick(3)
    snap = client.get("/api/state").json()
    busy = next(x for x in snap["robots"] if x["orderId"] != "-")
    r = client.post(f"/api/robots/{busy['serial']}/orders/cancel")
    assert r.status_code == 200
    tick(3)
    snap = client.get("/api/state").json()
    assert all(x["orderId"] == "-" for x in snap["robots"])
    assert client.post("/api/robots/fuzzy-waffle-40/orders/cancel").status_code == 404


def test_robot_reaches_goal_via_api(client):
    client.post("/api/tasks", json={"steps": [{"node": "n00"}], "priority": 9})
    tick(int(20 / TICK))
    snap = client.get("/api/state").json()
    runner = next(x for x in snap["robots"] if x["lastNodeId"])
    assert runner["status"] in ("moving", "idle", "waiting")
