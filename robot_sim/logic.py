"""Pure robot kinematics/state machine, no ROS imports (unit-testable).

Physics is intentionally minimal: rotate toward waypoint, drive straight,
collision with walls = stop + error. Manual control can leave the guide
path; resume() walks back to the nearest edge over an orthogonal L-path.
"""
from __future__ import annotations

import math

from common.graph import WarehouseGraph, orthogonal_return_path

LIN_SPEED = 1.2          # m/s
ROT_SPEED = math.pi / 2  # 90 deg/s
WAYPOINT_EPS = 0.06      # m
ANGLE_EPS = 0.03         # rad

IDLE = "idle"
MOVING = "moving"
RETURNING = "returning"
STUCK = "stuck"
MANUAL = "manual"


class RobotLogic:
    def __init__(self, graph: WarehouseGraph, x: float, y: float, theta: float = 0.0):
        self.graph = graph
        self.x = x
        self.y = y
        self.theta = theta
        self.state = IDLE
        self.operating_mode = "AUTOMATIC"
        self.order_id = ""
        self.order_update_id = 0
        self.last_node_id = graph.nearest_node(x, y)
        self.distance_since_last_node = 0.0
        self.errors: list[dict] = []
        self.waypoints: list[tuple[float, float]] = []
        self.waypoint_nodes: list[str] = []
        self.manual: dict | None = None  # {'kind': 'lin'|'rot', 'sign': +1|-1, 'remaining': s}
        self.vx = 0.0
        self.wz = 0.0

    # --- orders / actions -------------------------------------------------
    def set_order(self, order_id: str, update_id: int, points: list[dict]) -> None:
        if self.state == STUCK:
            return
        self.order_id = order_id
        self.order_update_id = update_id
        self.waypoints = [(p["x"], p["y"]) for p in points]
        self.waypoint_nodes = [p["nodeId"] for p in points]
        self.manual = None
        self.state = MOVING

    def stop(self) -> None:
        self.waypoints = []
        self.manual = None
        self.vx = self.wz = 0.0
        self.order_id = ""
        if self.state != STUCK:
            self.state = IDLE

    def manual_drive(self, direction: str, duration: float) -> None:
        if self.state == STUCK:
            return
        self.waypoints = []
        self.operating_mode = "MANUAL"
        self.state = MANUAL
        if direction in ("forward", "backward"):
            self.manual = {"kind": "lin", "sign": 1 if direction == "forward" else -1, "remaining": duration}
        elif direction in ("left", "right"):
            self.manual = {"kind": "rot", "sign": 1 if direction == "left" else -1, "remaining": duration}

    def resume(self) -> None:
        """Back to AUTOMATIC: if off-path, L-walk to nearest edge point first."""
        if self.state == STUCK:
            return
        self.manual = None
        self.operating_mode = "AUTOMATIC"
        self.errors = [e for e in self.errors if e["errorType"] not in ("wallCollision",)]
        _, _, px, py = self.graph.nearest_edge_point(self.x, self.y)
        off = math.hypot(self.x - px, self.y - py) > self.graph.edge_tolerance()
        if off:
            self.waypoints = orthogonal_return_path(self.x, self.y, px, py)
            self.waypoint_nodes = [""] * len(self.waypoints)
            self.state = RETURNING
        else:
            self.stop()

    def inject_fault(self) -> None:
        self.stop()
        self.state = STUCK
        if not any(e["errorType"] == "stuck" for e in self.errors):
            self.errors.append({"errorType": "stuck", "errorDescription": "injected fault", "errorLevel": "WARNING"})

    def clear_fault(self) -> None:
        self.errors = [e for e in self.errors if e["errorType"] != "stuck"]
        self.state = IDLE
        self.operating_mode = "AUTOMATIC"

    # --- simulation --------------------------------------------------------
    def tick(self, dt: float) -> list[str]:
        events: list[str] = []
        self.vx = self.wz = 0.0
        if self.state == STUCK or self.state == IDLE:
            return events
        if self.manual is not None:
            step = min(dt, self.manual["remaining"])
            self.manual["remaining"] -= step
            if self.manual["kind"] == "lin":
                self._try_move(
                    math.cos(self.theta) * self.manual["sign"] * LIN_SPEED * step,
                    math.sin(self.theta) * self.manual["sign"] * LIN_SPEED * step,
                    events)
            else:
                self.theta = (self.theta + self.manual["sign"] * ROT_SPEED * step) % (2 * math.pi)
                self.wz = self.manual["sign"] * ROT_SPEED
            if self.manual is not None and self.manual["remaining"] <= 1e-9:
                self.manual = None
                if self.state == MANUAL:
                    self.state = IDLE
            return events
        if not self.waypoints:
            if self.state == MOVING:
                self.state = IDLE
                self.order_id = ""
                events.append("order_done")
            elif self.state == RETURNING:
                self.state = IDLE
                self.last_node_id = self.graph.nearest_node(self.x, self.y)
                events.append("returned_to_path")
            return events
        tx, ty = self.waypoints[0]
        if math.hypot(tx - self.x, ty - self.y) < WAYPOINT_EPS:
            self._pop_waypoint(events)
            return events
        want = math.atan2(ty - self.y, tx - self.x)
        err = (want - self.theta + math.pi) % (2 * math.pi) - math.pi
        if abs(err) > ANGLE_EPS:
            step = min(ROT_SPEED * dt, abs(err))
            self.theta = (self.theta + math.copysign(step, err)) % (2 * math.pi)
            self.wz = math.copysign(ROT_SPEED, err)
        else:
            dx, dy = tx - self.x, ty - self.y
            dist = math.hypot(dx, dy)
            if dist < WAYPOINT_EPS:
                self._pop_waypoint(events)
            else:
                step = min(LIN_SPEED * dt, dist)
                self._try_move(dx / dist * step, dy / dist * step, events)
                if math.hypot(tx - self.x, ty - self.y) < WAYPOINT_EPS:
                    self._pop_waypoint(events)
        self.distance_since_last_node += abs(self.vx) * dt
        return events

    def _pop_waypoint(self, events: list[str]) -> None:
        self.waypoints.pop(0)
        node = self.waypoint_nodes.pop(0) if self.waypoint_nodes else ""
        if node:
            self.last_node_id = node
            self.distance_since_last_node = 0.0
        if not self.waypoints and self.state == MOVING:
            self.state = IDLE
            self.order_id = ""
            events.append("order_done")
        elif not self.waypoints and self.state == RETURNING:
            self.state = IDLE
            self.last_node_id = self.graph.nearest_node(self.x, self.y)
            events.append("returned_to_path")

    def _try_move(self, dx: float, dy: float, events: list[str]) -> None:
        nx, ny = self.x + dx, self.y + dy
        if not self.graph.inside_bounds(nx, ny):
            self.stop()
            self.errors.append({"errorType": "wallCollision", "errorDescription": "hit warehouse wall", "errorLevel": "WARNING"})
            events.append("wall_stop")
            return
        self.x, self.y = nx, ny
        self.vx = math.copysign(LIN_SPEED, dx) if dx else 0.0

    def status(self) -> dict:
        target = self.waypoint_nodes[0] if self.waypoint_nodes else ""
        return {
            "x": round(self.x, 3), "y": round(self.y, 3), "theta": round(self.theta, 3),
            "state": self.state, "operatingMode": self.operating_mode,
            "orderId": self.order_id, "orderUpdateId": self.order_update_id,
            "lastNodeId": self.last_node_id, "targetNodeId": target,
            "distanceSinceLastNode": round(self.distance_since_last_node, 2),
            "vx": round(self.vx, 3), "wz": round(self.wz, 3),
            "errors": self.errors,
        }
