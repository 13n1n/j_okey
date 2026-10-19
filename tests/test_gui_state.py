import pytest

from gui import state as gs


def sample_msg(**over):
    msg = {
        "serialNumber": "sleepy-teapot-42",
        "mobileRobotPosition": {"x": 3.14159, "y": 2.0, "theta": 1.23456},
        "operatingMode": "AUTOMATIC",
        "driving": True,
        "orderId": "ord-7",
        "lastNodeId": "n22",
        "errors": [{"errorType": "stuck", "errorDescription": "", "errorLevel": "WARNING"}],
    }
    msg.update(over)
    return msg


def test_robot_view_compact():
    v = gs.robot_view(sample_msg())
    assert v["name"] == "sleepy-teapot-42"
    assert v["x"] == 3.142 and v["theta"] == 1.235
    assert v["driving"] is True and v["mode"] == "AUTOMATIC"
    assert v["errors"] == ["stuck"]


def test_robot_view_tolerates_empty():
    v = gs.robot_view({})
    assert v["name"] == "" and v["x"] == 0.0 and v["errors"] == []


def test_snapshot_shape():
    snap = gs.snapshot({"map": "normal"}, [{"name": "a"}], [gs.robot_view(sample_msg())],
                       {"a": "ONLINE"})
    assert snap["world"]["map"] == "normal"
    assert snap["robots"][0]["name"] == "sleepy-teapot-42"
    assert snap["connections"] == {"a": "ONLINE"}


def test_command_manual_drive():
    kind, payload = gs.apply_command({"type": "manualDrive", "name": "bot", "direction": "left"})
    assert kind == "instantActions"
    action = payload["actions"][0]
    assert action["actionType"] == "manualDrive"
    params = {p["key"]: p["value"] for p in action["actionParameters"]}
    assert params == {"direction": "left", "durationMs": 500}


def test_command_simple_actions():
    for atype in ("stop", "resume", "injectFault", "clearFault"):
        kind, payload = gs.apply_command({"type": atype, "name": "bot"})
        assert kind == "instantActions"
        assert payload["actions"][0]["actionType"] == atype


def test_command_fleet_control():
    assert gs.apply_command({"type": "addRobot"}) == ("control", {"type": "addRobot"})
    assert gs.apply_command({"type": "removeRobot", "name": "bot"}) == \
        ("control", {"type": "removeRobot", "name": "bot"})


@pytest.mark.parametrize("cmd", [
    {},
    {"type": "manualDrive", "name": "bot", "direction": "up"},
    {"type": "manualDrive", "direction": "left"},
    {"type": "stop"},
    {"type": "removeRobot", "name": ""},
    {"type": "dance", "name": "bot"},
])
def test_command_invalid(cmd):
    assert gs.apply_command(cmd) is None
