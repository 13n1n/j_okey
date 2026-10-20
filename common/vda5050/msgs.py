"""VDA5050 v2.1 (uagv) wire subset: topic builder + message factory/validator.

Subset covers order / state / connection / instantActions with the mandatory
fields of the official JSON schemas; extra convenience fields are documented
in docs/vda5050.md as deviations.
"""
from __future__ import annotations

import datetime
import json

INTERFACE = "uagv"
TOPIC_VERSION = "v2.0"
SPEC_VERSION = "2.1.0"
MANUFACTURER = "j_okey"

OPERATING_MODES = ("STARTUP", "AUTOMATIC", "SEMIAUTOMATIC", "INTERVENED", "MANUAL", "SERVICE", "TEACH_IN")
CONNECTION_STATES = ("ONLINE", "OFFLINE", "HIBERNATING", "CONNECTION_BROKEN")


def topics_for(serial: str) -> dict[str, str]:
    base = f"{INTERFACE}/{TOPIC_VERSION}/{MANUFACTURER}/{serial}"
    return {
        "order": f"{base}/order",
        "state": f"{base}/state",
        "connection": f"{base}/connection",
        "instantActions": f"{base}/instantActions",
        "events": f"{base}/events",  # deviation: per-part execution reports
    }


def _now() -> str:
    return datetime.datetime.now(datetime.timezone.utc).isoformat(timespec="seconds").replace("+00:00", "Z")


def _header(serial: str, header_id: int) -> dict:
    return {
        "headerId": header_id,
        "timestamp": _now(),
        "version": SPEC_VERSION,
        "manufacturer": MANUFACTURER,
        "serialNumber": serial,
    }


def make_order(serial: str, header_id: int, order_id: str, update_id: int,
               path: list[dict], program: list[dict] | None = None) -> dict:
    """path: [{'nodeId','x','y'}, ...] ordered driving route (for the GUI).
    program (deviation): primitive parts the robot executes statically -
    [{'op':'go','dir':'forward','units':1,'node':id},
     {'op':'turn','deg':+-90|180}, {'op':'wait','seconds':s}]."""
    nodes = []
    for seq, p in enumerate(path):
        nodes.append({
            "nodeId": p["nodeId"],
            "sequenceId": seq,
            "released": True,
            "nodePosition": {"x": p["x"], "y": p["y"], "theta": 0.0, "mapId": "warehouse"},
            "actions": [],
            "startNodeId": p.get("startNodeId", ""),  # deviation: convenience link for edges
        })
    edges = []
    for seq, (a, b) in enumerate(zip(path, path[1:])):
        edges.append({
            "edgeId": f"{a['nodeId']}->{b['nodeId']}",
            "sequenceId": seq,
            "released": True,
            "startNodeId": a["nodeId"],  # deviation: v2.1 derives from sequence, we keep explicit
            "endNodeId": b["nodeId"],
            "actions": [],
        })
    msg = _header(serial, header_id)
    msg.update({"orderId": order_id, "orderUpdateId": update_id, "nodes": nodes, "edges": edges})
    if program is not None:
        msg["program"] = program
    return msg


def make_state(serial: str, header_id: int, *, order_id: str, order_update_id: int,
               last_node_id: str, x: float, y: float, theta: float,
               driving: bool, paused: bool, operating_mode: str, errors: list[dict],
               distance_since_last_node: float, vx: float = 0.0, wz: float = 0.0,
               part_index: int = 0, program_parts: int = 0) -> dict:
    msg = _header(serial, header_id)
    msg.update({
        "orderId": order_id,
        "orderUpdateId": order_update_id,
        "lastNodeId": last_node_id,
        "lastNodeSequenceId": 0,
        "nodeStates": [],
        "edgeStates": [],
        "driving": driving,
        "paused": paused,
        "partIndex": part_index,            # deviation: program progress
        "programParts": program_parts,      # deviation: program length
        "mobileRobotPosition": {"x": x, "y": y, "theta": theta, "mapId": "warehouse", "localized": True},
        "velocity": {"v": vx, "w": wz},
        "distanceSinceLastNode": distance_since_last_node,
        "actionStates": [],
        "instantActionStates": [],
        "powerSupply": {"batteryLevel": 87},
        "operatingMode": operating_mode,
        "errors": errors,
        "safetyState": {"eStop": False},
    })
    return msg


def make_connection(serial: str, header_id: int, conn_state: str) -> dict:
    msg = _header(serial, header_id)
    msg["connectionState"] = conn_state
    return msg


def make_instant_actions(serial: str, header_id: int, actions: list[dict]) -> dict:
    """actions: [{'actionType', 'actionParameters': [{'key','value'}]}]."""
    out = []
    for i, a in enumerate(actions):
        out.append({
            "actionId": f"ia-{header_id}-{i}",
            "actionType": a["actionType"],
            "blockingType": "SOFT",
            "actionParameters": a.get("actionParameters", []),
        })
    msg = _header(serial, header_id)
    msg["actions"] = out
    return msg


def encode(msg: dict) -> str:
    return json.dumps(msg)


def decode(raw: str | bytes) -> dict:
    return json.loads(raw)


def validate(msg: dict) -> list[str]:
    """Cheap structural check; returns list of problems (empty = ok)."""
    problems = []
    for field in ("headerId", "timestamp", "version", "manufacturer", "serialNumber"):
        if field not in msg:
            problems.append(f"missing {field}")
    if "nodes" in msg:  # order
        for field in ("orderId", "orderUpdateId", "edges"):
            if field not in msg:
                problems.append(f"order missing {field}")
    if "connectionState" in msg and msg["connectionState"] not in CONNECTION_STATES:
        problems.append("bad connectionState")
    if "operatingMode" in msg and msg["operatingMode"] not in OPERATING_MODES:
        problems.append("bad operatingMode")
    return problems
