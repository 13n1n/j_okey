import json

from common.vda5050 import msgs


def test_topic_structure():
    t = msgs.topics_for("sleepy-teapot-42")
    assert t["order"] == "uagv/v2.0/j_okey/sleepy-teapot-42/order"
    assert t["state"] == "uagv/v2.0/j_okey/sleepy-teapot-42/state"
    assert t["connection"] == "uagv/v2.0/j_okey/sleepy-teapot-42/connection"
    assert t["instantActions"] == "uagv/v2.0/j_okey/sleepy-teapot-42/instantActions"


def test_order_shape_and_roundtrip():
    path = [
        {"nodeId": "n00", "x": 1.0, "y": 9.0},
        {"nodeId": "n01", "x": 3.0, "y": 9.0},
    ]
    order = msgs.make_order("bot", 7, "ord-1", 0, path)
    assert msgs.validate(order) == []
    assert order["nodes"][0]["nodePosition"]["x"] == 1.0
    assert order["edges"][0]["endNodeId"] == "n01"
    assert order["serialNumber"] == "bot"
    decoded = msgs.decode(msgs.encode(order))
    assert decoded == order
    assert msgs.validate(decoded) == []


def test_state_required_fields():
    st = msgs.make_state("bot", 1, order_id="", order_update_id=0,
                         last_node_id="n00", x=1.0, y=2.0, theta=0.5,
                         driving=True, paused=False, operating_mode="AUTOMATIC",
                         errors=[], distance_since_last_node=0.4)
    assert msgs.validate(st) == []
    for field in ("driving", "operatingMode", "mobileRobotPosition", "errors",
                  "powerSupply", "safetyState", "lastNodeId"):
        assert field in st
    assert st["mobileRobotPosition"]["x"] == 1.0


def test_connection_and_validation():
    msg = msgs.make_connection("bot", 1, "ONLINE")
    assert msgs.validate(msg) == []
    bad = msgs.make_connection("bot", 1, "MAYBE")
    assert "bad connectionState" in msgs.validate(bad)
    bad_state = msgs.make_state("bot", 1, order_id="", order_update_id=0,
                                last_node_id="", x=0, y=0, theta=0, driving=False,
                                paused=False, operating_mode="TURBO", errors=[],
                                distance_since_last_node=0)
    assert "bad operatingMode" in msgs.validate(bad_state)


def test_instant_actions_shape():
    ia = msgs.make_instant_actions("bot", 3, [{
        "actionType": "manualDrive",
        "actionParameters": [{"key": "direction", "value": "forward"},
                             {"key": "durationMs", "value": 500}],
    }])
    assert msgs.validate(ia) == []
    action = ia["actions"][0]
    assert action["actionId"] == "ia-3-0"
    assert {p["key"]: p["value"] for p in action["actionParameters"]}["direction"] == "forward"


def test_no_cyrillic_on_the_wire():
    order = msgs.make_order("bot", 1, "ord", 0, [{"nodeId": "n", "x": 0, "y": 0}])
    st = msgs.make_state("bot", 1, order_id="", order_update_id=0, last_node_id="",
                         x=0, y=0, theta=0, driving=False, paused=False,
                         operating_mode="AUTOMATIC", errors=[],
                         distance_since_last_node=0)
    raw = msgs.encode(order) + msgs.encode(st)
    assert all(ord(c) < 128 for c in raw)
