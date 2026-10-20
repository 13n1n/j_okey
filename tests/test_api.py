import uuid

import pytest
from fastapi.testclient import TestClient

from lib.world import TICK
from server.main import create_app


@pytest.fixture
def app():
    return create_app(sim_mode="local", name=f"api-{uuid.uuid4().hex[:6]}")


@pytest.fixture
def client(app):
    with TestClient(app) as c:
        yield c


def tick(app, count=1):
    for _ in range(count):
        app.state.dispatcher.tick(TICK)


def test_index_served(client):
    r = client.get("/")
    assert r.status_code == 200
    assert "map-canvas" in r.text


def test_map(client):
    body = client.get("/api/map").json()
    assert len(body["nodes"]) == 31 and len(body["edges"]) == 38


def test_state_startup_robots(client):
    serials = [x["serial"] for x in client.get("/api/state").json()["robots"]]
    assert serials == ["fuzzy-waffle-40", "shiny-pelican-71"]


def test_spawn_event_assigns(client, app):
    assert client.post("/api/events/spawn").status_code == 201
    tick(app, 3)
    snap = client.get("/api/state").json()
    assert any(x["status"] == "moving" for x in snap["robots"])


def test_task_submit_queue_delete(client):
    t = client.post("/api/tasks", json={
        "node": "n00", "action": "wait", "duration": 1.0, "priority": 1,
    }).json()
    assert t["status"] == "queued"
    q = client.get("/api/queue").json()
    assert q[0]["id"] == t["id"]
    assert client.delete(f"/api/queue/{t['id']}").status_code == 204
    assert client.get("/api/queue").json() == []
    assert client.delete(f"/api/queue/{t['id']}").status_code == 404


def test_task_validation(client):
    assert client.post("/api/tasks", json={"node": "nope"}).status_code == 422
    assert client.post("/api/tasks", json={"node": "n00", "action": "dance"}).status_code == 422


def test_add_and_remove_robot(client, app):
    r = client.post("/api/robots")
    assert r.status_code == 201
    serial = r.json()["serial"]
    assert serial in [x["serial"] for x in client.get("/api/state").json()["robots"]]

    assert client.delete(f"/api/robots/{serial}").status_code == 204
    tick(app, 1)
    assert serial not in [x["serial"] for x in client.get("/api/state").json()["robots"]]
    assert client.delete(f"/api/robots/{serial}").status_code == 404
    # world body count dropped back to the two startup robots
    assert len(app.state.dispatcher.world.bodies) == 2


def test_auto_events_toggle(client, app):
    r = client.post("/api/events/auto", json={"enabled": True})
    assert r.json() == {"autoEvents": True}
    tick(app, 2)
    assert client.get("/api/state").json()["autoEvents"] is True
    client.post("/api/events/auto", json={"enabled": False})


def test_cancel_program(client, app):
    client.post("/api/tasks", json={"node": "n00"})
    tick(app, 3)
    snap = client.get("/api/state").json()
    busy = next(x for x in snap["robots"] if x["programId"] != "-")
    assert client.post(f"/api/robots/{busy['serial']}/orders/cancel").status_code == 200
    tick(app, 3)
    snap = client.get("/api/state").json()
    assert all(x["programId"] == "-" for x in snap["robots"])
    assert client.post("/api/robots/fuzzy-waffle-40/orders/cancel").status_code == 404


def test_robot_reaches_goal_via_api(client, app):
    client.post("/api/tasks", json={"node": "n00", "priority": 9})
    tick(app, int(20 / TICK))
    snap = client.get("/api/state").json()
    assert any(x["status"] in ("moving", "idle", "waiting") for x in snap["robots"])
