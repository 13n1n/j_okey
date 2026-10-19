import time

from common.names import robot_name
from orchestrator.fleet import Fleet


def make_state(sn, driving=False, order="", errors=None, mode="AUTOMATIC"):
    return {
        "serialNumber": sn,
        "driving": driving,
        "orderId": order,
        "operatingMode": mode,
        "errors": errors or [],
        "lastNodeId": "n00",
        "mobileRobotPosition": {"x": 1.0, "y": 1.0, "theta": 0.0},
    }


def test_unique_funny_names():
    taken = []
    for _ in range(50):
        taken.append(robot_name(taken))
    assert len(set(taken)) == 50
    assert all(n.isascii() and n.replace("-", "").isalnum() for n in taken)


def test_fleet_statuses():
    f = Fleet()
    now = time.time()
    f.entry("a").update_state(make_state("a"), now)
    f.entry("b").update_state(make_state("b", driving=True, order="o1"), now)
    f.entry("c").update_state(make_state("c", order="o2"), now)
    f.entry("d").update_state(make_state("d", mode="MANUAL"), now)
    f.entry("e").update_state(make_state("e", errors=[{"errorType": "stuck"}]), now)
    f.entry("f")  # never reported
    s = {r["name"]: r["status"] for r in f.summary()}
    assert s["a"] == "idle"
    assert s["b"] == "active"
    assert s["c"] == "with task"
    assert s["d"] == "manual"
    assert s["e"] == "stuck"
    assert s["f"] == "offline"


def test_fleet_staleness_marks_offline():
    f = Fleet()
    now = time.time()
    f.entry("a").update_state(make_state("a"), now)
    f.entry("b").update_state(make_state("b"), now - 10.0)
    went = f.sweep(now)
    assert f.robots["a"].online
    assert not f.robots["b"].online
    assert went == ["b"]
    assert f.robots["b"].summary()["status"] == "offline"


def test_forget():
    f = Fleet()
    f.entry("a").update_state(make_state("a"), time.time())
    f.forget("a")
    assert f.names() == []
