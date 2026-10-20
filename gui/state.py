"""Pure GUI logic: shaping MQTT snapshots for the browser and mapping
control commands back to MQTT payloads. No IO here (unit-testable)."""
from __future__ import annotations

import datetime

MANUAL_MS = 500
ROBOT_LIMIT = "1 CPU / 128 MB"


def limits_for(container_name: str) -> str:
    """Robot containers are capped at setup; services are not."""
    return ROBOT_LIMIT if container_name.endswith(("-sim", "-bridge")) else "unlimited"


def uptime_seconds(started_at, now: float) -> int | None:
    """Podman StartedAt: RFC3339 string or unix seconds (podman >= 5)."""
    if started_at is None:
        return None
    if isinstance(started_at, (int, float)):
        return max(0, int(now - started_at))
    try:
        ts = datetime.datetime.fromisoformat(str(started_at).replace("Z", "+00:00"))
        return max(0, int(now - ts.timestamp()))
    except ValueError:
        return None


def normalize_containers(raw: list[dict]) -> list[dict]:
    """Flatten `podman ps -a --format json` entries to the shape the GUI uses.
    Pod infra containers are noise - dropped."""
    out = []
    for c in raw:
        names = c.get("Names", [])
        if isinstance(names, str):
            names = [names]
        name = names[0] if names else c.get("Id", "")[:12]
        if name.endswith("-infra"):
            continue
        out.append({
            "name": name,
            "pod": c.get("Pod") or "",
            "image": c.get("Image", ""),
            "state": c.get("State", "?"),
            "status": c.get("Status", ""),
            "started_at": c.get("StartedAt"),
        })
    return out


def pod_name_map(pods_raw: list[dict]) -> dict[str, str]:
    """Map podman pod Id -> human pod Name."""
    out = {}
    for p in pods_raw:
        if isinstance(p, dict):
            out[p.get("Id", "")] = p.get("Name", "")
    return out


def system_rows(containers: list[dict], telemetry: dict[str, dict],
                now: float) -> list[dict]:
    """Join podman container listing with process telemetry by name."""
    rows = []
    for c in containers:
        name = c.get("name", "")
        t = telemetry.get(name, {})
        started = uptime_seconds(c.get("started_at"), now)
        if started is None and t.get("uptime_s") is not None:
            started = t["uptime_s"]
        rows.append({
            "name": name,
            "pod": c.get("pod", ""),
            "image": (c.get("image") or "").split("/")[-1],
            "state": c.get("state", "?"),
            "status": c.get("status", ""),
            "uptime_s": started,
            "cpu_pct": t.get("cpu_pct"),
            "mem_mb": t.get("mem_mb"),
            "limits": limits_for(name),
        })
    return sorted(rows, key=lambda r: (r["pod"], r["name"]))


def robot_view(state_msg: dict) -> dict:
    """Compact per-robot view sent to the browser every push."""
    pos = state_msg.get("mobileRobotPosition", {})
    return {
        "name": state_msg.get("serialNumber", ""),
        "x": round(pos.get("x", 0.0), 3),
        "y": round(pos.get("y", 0.0), 3),
        "theta": round(pos.get("theta", 0.0), 3),
        "mode": state_msg.get("operatingMode", ""),
        "driving": bool(state_msg.get("driving")),
        "orderId": state_msg.get("orderId", ""),
        "lastNodeId": state_msg.get("lastNodeId", ""),
        "errors": [e.get("errorType", "") for e in state_msg.get("errors", [])],
    }


def snapshot(world: dict | None, fleet: list[dict],
             robots: list[dict], connections: dict[str, str]) -> dict:
    return {
        "world": world,
        "fleet": fleet,
        "robots": robots,
        "connections": connections,
    }


def apply_command(cmd: dict) -> tuple[str, dict] | None:
    """Map a browser control command to (mqtt_kind, payload).

    mqtt_kind: 'instantActions' (needs a robot topic) or 'control'.
    Returns None for unknown/invalid commands.
    """
    ctype = cmd.get("type", "")
    if ctype == "addRobot":
        return "control", {"type": "addRobot"}
    if ctype == "removeRobot":
        name = cmd.get("name", "")
        if name:
            return "control", {"type": "removeRobot", "name": name}
        return None
    if ctype in ("changeMap",):
        name = cmd.get("map", "")
        if name:
            return "control", {"type": "changeMap", "map": name}
        return None
    if ctype in ("spawnEvent", "toggleEvents"):
        return "control", {"type": ctype}
    if ctype == "console":
        term, line = str(cmd.get("term", "")), str(cmd.get("cmd", ""))
        if term and line:
            return "console", {"term": term, "cmd": line}
        return None
    robot = cmd.get("name", "")
    if not robot:
        return None
    if ctype == "manualDrive":
        direction = cmd.get("direction", "")
        if direction not in ("forward", "backward", "left", "right"):
            return None
        duration = int(cmd.get("durationMs", MANUAL_MS))
        return "instantActions", {
            "actions": [{
                "actionType": "manualDrive",
                "actionParameters": [
                    {"key": "direction", "value": direction},
                    {"key": "durationMs", "value": duration},
                ],
            }],
        }
    if ctype in ("stop", "resume", "injectFault", "clearFault"):
        return "instantActions", {"actions": [{"actionType": ctype}]}
    return None
