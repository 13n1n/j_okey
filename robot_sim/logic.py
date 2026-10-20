"""Pure robot kinematics/state machine, no ROS imports (unit-testable).

The robot is a dumb executor of a *program*: an ordered list of primitive
parts - go <forward|backward> N units, turn +-90/180 deg, wait S seconds
(1 unit = one cell-to-cell hop = 1 map meter). It reports an event right
after every completed part and starts the next part immediately.

Physics is intentionally minimal: exact-speed motion, wall contact = stop
+ error. Manual control can leave the guide path; resume() walks back to
the nearest edge over an orthogonal L-path.
"""
from __future__ import annotations

import math

from common.graph import WarehouseGraph, orthogonal_return_path

LIN_SPEED = 1.5          # units/s (one unit = one edge hop)
ROT_SPEED = math.radians(140.0)  # rad/s
UNIT = 1.0               # meters per unit (= edge length of the maps)
POS_EPS = 1e-6           # positional snap tolerance at part end

IDLE = "idle"
MOVING = "moving"
PAUSED = "paused"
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
        self.program: list[dict] = []   # [{"op": go|turn|wait, ...}]
        self.part_index = 0
        self.part_progress = 0.0        # s into wait, m into go, rad into turn
        self.paused = False
        self.manual: dict | None = None  # {'kind': 'lin'|'rot', 'sign': +1|-1, 'remaining': s}
        self.waypoints: list[tuple[float, float]] = []  # RETURNING L-path back to the grid
        self.vx = 0.0
        self.wz = 0.0

    # --- orders / actions -------------------------------------------------
    def set_order(self, order_id: str, update_id: int, program: list[dict]) -> None:
        if self.state == STUCK:
            return
        self.order_id = order_id
        self.order_update_id = update_id
        self.program = [dict(p) for p in program]
        self.part_index = 0
        self.part_progress = 0.0
        self.paused = False
        self.manual = None
        self.state = MOVING if self.program else IDLE

    def pause_order(self) -> None:
        """Freeze program execution where it stands (mid-part is fine)."""
        if self.state == MOVING:
            self.paused = True
            self.state = PAUSED
            self.vx = self.wz = 0.0

    def resume_order(self) -> None:
        if self.state == PAUSED:
            self.paused = False
            self.state = MOVING

    def stop(self) -> None:
        self.program = []
        self.part_index = 0
        self.part_progress = 0.0
        self.paused = False
        self.manual = None
        self.vx = self.wz = 0.0
        self.order_id = ""
        if self.state != STUCK:
            self.state = IDLE

    def manual_drive(self, direction: str, duration: float) -> None:
        if self.state == STUCK:
            return
        self.stop()  # manual control cancels any program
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

    # --- program execution ---------------------------------------------------
    def tick(self, dt: float) -> list[dict]:
        """Advance one dt; returns events (partDone / orderDone / ...) to publish."""
        events: list[dict] = []
        self.vx = self.wz = 0.0
        if self.state in (STUCK, IDLE, PAUSED):
            return events
        if self.manual is not None:
            self._tick_manual(dt, events)
            return events
        if self.state == RETURNING:
            self._tick_returning(dt, events)
            return events
        # MOVING: run program parts back to back
        while self.state == MOVING and dt > POS_EPS:
            if self.part_index >= len(self.program):
                self._finish_program(events)
                break
            dt = self._tick_part(dt, events)
        return events

    def _tick_part(self, dt: float, events: list[dict]) -> float:
        """Execute the current part for up to dt; returns unused dt."""
        part = self.program[self.part_index]
        op = part.get("op")
        if op == "go":
            rem = float(part.get("units", 1)) * UNIT - self.part_progress
            step = min(LIN_SPEED * dt, rem)
            sign = 1.0 if part.get("dir", "forward") == "forward" else -1.0
            if not self._try_move(math.cos(self.theta) * sign * step,
                                  math.sin(self.theta) * sign * step, events):
                return 0.0  # wall hit: program dropped
            self.part_progress += step
            self.distance_since_last_node += step
            if self.part_progress >= float(part.get("units", 1)) * UNIT - POS_EPS:
                node = part.get("node", "")
                if node and node in self.graph.nodes:
                    self.x = self.graph.nodes[node]["x"]  # snap: exact cell geometry
                    self.y = self.graph.nodes[node]["y"]
                    self.last_node_id = node
                    self.distance_since_last_node = 0.0
                self._part_done(events)
            return dt - step / LIN_SPEED
        if op == "turn":
            target = math.radians(float(part.get("deg", 90)))
            rem = abs(target) - self.part_progress
            step = min(ROT_SPEED * dt, rem)
            self.theta = (self.theta + math.copysign(step, target)) % (2 * math.pi)
            self.wz = math.copysign(ROT_SPEED, target)
            self.part_progress += step
            if self.part_progress >= abs(target) - 1e-9:
                self._part_done(events)
            return dt - step / ROT_SPEED
        if op == "wait":
            rem = float(part.get("seconds", 0.0)) - self.part_progress
            step = min(dt, rem)
            self.part_progress += step
            if self.part_progress >= float(part.get("seconds", 0.0)) - 1e-9:
                self._part_done(events)
            return dt - step
        # unknown op: skip it (orchestrator bug, don't brick the robot)
        self._part_done(events)
        return dt

    def _part_done(self, events: list[dict]) -> None:
        part = self.program[self.part_index]
        events.append({"type": "partDone", "orderId": self.order_id,
                       "partIndex": self.part_index, "part": dict(part),
                       "nodeId": self.last_node_id})
        self.part_index += 1
        self.part_progress = 0.0
        if self.part_index >= len(self.program):
            self._finish_program(events)

    def _finish_program(self, events: list[dict]) -> None:
        self.state = IDLE
        events.append({"type": "orderDone", "orderId": self.order_id,
                       "nodeId": self.last_node_id})
        self.order_id = ""

    # --- manual / returning ------------------------------------------------
    def _tick_manual(self, dt: float, events: list[dict]) -> None:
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

    def _tick_returning(self, dt: float, events: list[dict]) -> None:
        if not self.waypoints:
            self.state = IDLE
            self.last_node_id = self.graph.nearest_node(self.x, self.y)
            events.append({"type": "returnedToPath", "nodeId": self.last_node_id})
            return
        tx, ty = self.waypoints[0]
        want = math.atan2(ty - self.y, tx - self.x)
        err = (want - self.theta + math.pi) % (2 * math.pi) - math.pi
        if abs(err) > 0.03:
            step = min(ROT_SPEED * dt, abs(err))
            self.theta = (self.theta + math.copysign(step, err)) % (2 * math.pi)
            self.wz = math.copysign(ROT_SPEED, err)
        else:
            dist = math.hypot(tx - self.x, ty - self.y)
            step = min(LIN_SPEED * dt, dist)
            self._try_move((tx - self.x) / dist * step, (ty - self.y) / dist * step, events)
            if math.hypot(tx - self.x, ty - self.y) < 0.02:
                self.waypoints.pop(0)
                if self.waypoint_nodes:
                    self.waypoint_nodes.pop(0)

    def _try_move(self, dx: float, dy: float, events: list[dict]) -> bool:
        nx, ny = self.x + dx, self.y + dy
        if not self.graph.inside_bounds(nx, ny):
            self.stop()
            self.errors.append({"errorType": "wallCollision", "errorDescription": "hit warehouse wall", "errorLevel": "WARNING"})
            events.append({"type": "wallStop", "nodeId": self.last_node_id})
            return False
        self.x, self.y = nx, ny
        self.vx = math.copysign(LIN_SPEED, dx) if dx else 0.0
        return True

    # --- status ---------------------------------------------------------------
    def target_node(self) -> str:
        for i in range(self.part_index, len(self.program)):
            p = self.program[i]
            if p.get("op") == "go":
                return str(p.get("node", ""))
            if p.get("op") != "turn":
                break
        return ""

    def status(self) -> dict:
        return {
            "x": round(self.x, 3), "y": round(self.y, 3), "theta": round(self.theta, 3),
            "state": self.state, "operatingMode": self.operating_mode,
            "orderId": self.order_id, "orderUpdateId": self.order_update_id,
            "lastNodeId": self.last_node_id, "targetNodeId": self.target_node(),
            "partIndex": self.part_index,
            "programParts": len(self.program),
            "paused": self.paused,
            "distanceSinceLastNode": round(self.distance_since_last_node, 2),
            "vx": round(self.vx, 3), "wz": round(self.wz, 3),
            "errors": self.errors,
        }
