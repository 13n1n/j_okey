"""Fleet state aggregation: latest robot states, connectivity, staleness."""
from __future__ import annotations

import time


class RobotEntry:
    def __init__(self, serial: str):
        self.serial = serial
        self.state: dict = {}
        self.last_seen = 0.0
        self.online = False
        self.goal: str = ""
        self.order_id: str = ""
        self.collided_until = 0.0
        self.in_contact = False
        self.mission: int | None = None   # mission id while reserved by director
        self.idle_since: float | None = None
        self.parked = False
        self.offline_blocked = False      # node block armed for this offline episode
        self.route: list[str] | None = None     # node path of the active program
        self.route_purpose: str = ""            # mission | wander | park
        self.route_meta: dict = {}
        self.program: list[dict] = []           # primitive parts being executed
        self.plan_t0: float = 0.0               # schedule anchor (abs time of part 0 start)
        self.part_index: int = 0                # parts confirmed done via events
        self.last_order_id: str = ""
        self.wait_since: float | None = None
        self.paused_since: float | None = None

    def update_state(self, state: dict, now: float) -> None:
        self.state = state
        self.last_seen = now
        self.online = True

    def stale(self, now: float, timeout: float = 3.0) -> bool:
        return self.last_seen == 0.0 or now - self.last_seen > timeout

    def stuck(self) -> bool:
        return any(e.get("errorType") == "stuck" for e in self.state.get("errors", []))

    def busy(self) -> bool:
        return bool(self.state.get("driving")) or bool(self.state.get("orderId"))

    def program_active(self) -> bool:
        return self.route is not None and self.part_index < len(self.program)

    def summary(self) -> dict:
        if self.stuck():
            status = "stuck"
        elif not self.online:
            status = "offline"
        elif self.state.get("operatingMode") == "MANUAL":
            status = "manual"
        elif self.state.get("driving"):
            status = "active"
        elif self.state.get("orderId"):
            status = "with task"
        else:
            status = "idle"
        pos = self.state.get("mobileRobotPosition", {})
        return {
            "name": self.serial,
            "status": status,
            "position": [round(pos.get("x", 0.0), 2), round(pos.get("y", 0.0), 2)],
            "lastNodeId": self.state.get("lastNodeId", ""),
            "orderId": self.state.get("orderId", ""),
            "goal": self.goal,
            "errors": [e.get("errorType", "") for e in self.state.get("errors", [])],
        }


class Fleet:
    def __init__(self):
        self.robots: dict[str, RobotEntry] = {}

    def entry(self, serial: str) -> RobotEntry:
        if serial not in self.robots:
            self.robots[serial] = RobotEntry(serial)
        return self.robots[serial]

    def forget(self, serial: str) -> None:
        self.robots.pop(serial, None)

    def names(self) -> list[str]:
        return sorted(self.robots)

    def sweep(self, now: float, timeout: float = 3.0) -> list[str]:
        """Mark stale robots offline, return names that just went offline."""
        went_offline = []
        for r in self.robots.values():
            was = r.online
            if r.stale(now, timeout):
                r.online = False
            if was and not r.online:
                went_offline.append(r.serial)
        return went_offline

    def summary(self) -> list[dict]:
        return [r.summary() for r in self.robots.values()]
