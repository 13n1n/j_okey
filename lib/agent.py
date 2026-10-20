"""RobotAgent: the operational layer (VDA5050 order executor + drive policy).

Consumes Orders, steers its physical Body node-by-node (motion setpoints
only — the world owns motion, walls and the 160 deg/s pivot), runs node
actions (wait = timed dwell; pick/drop = instant, API-only for now) and
emits VDA5050 State at 5 Hz. Works identically inside the local sim and the
ROS2 node.

Drive policy: face the target, then drive forward at a constant SPEED.
Backward is a supported body primitive but never commanded here.
"""
from __future__ import annotations

import math
from collections.abc import Callable

from .models import WAIT
from .vda5050 import Action, ActionState, AgvPosition, Error, Order, OrderEdge, OrderNode, State
from .world import Body, angle_diff

SPEED = 1.5  # m/s, constant, forward only
ALIGNED = math.radians(2.0)  # heading tolerance before driving off
REACH = 0.15  # m: node considered reached
STATE_PERIOD = 0.2  # s: state emission rate
GRIND_LIMIT = 0.5  # s of pushing into a wall before flagging an error

IDLE = "idle"
MOVING = "moving"
WAITING = "waiting"
ERROR = "error"


class RobotAgent:
    """Order executor. A node counts as passed the moment the body stands on it
    (lastNodeId updates immediately); its actions run right after, dwelling if
    the node carries a `wait`."""

    def __init__(self, serial: str, body: Body, state_sink: Callable[[State], None]):
        self.serial = serial
        self.body = body
        self._sink = state_sink
        self._order: Order | None = None
        self._node_index = 0  # next target = order.nodes[_node_index]
        self._dwell = 0.0
        self._action_states: list[ActionState] = []
        self._errors: list[Error] = []
        self._grind_time = 0.0
        self._state_timer = 0.0
        self._last_known_node = ""

    # --- order intake -------------------------------------------------------
    def receive_order(self, serial: str, order: Order) -> None:
        self._reset()
        if order.nodes:  # empty order = cancel (VDA5050 convention)
            self._order = order
        self._sink(self.build_state())  # report acceptance/cancellation immediately

    def cancel(self) -> None:
        self._reset()

    def _reset(self) -> None:
        self._order = None
        self._action_states = []
        self._errors = []
        self._dwell = 0.0
        self._grind_time = 0.0
        self._node_index = 0

    # --- simulation ----------------------------------------------------------
    def tick(self, dt: float) -> None:
        if self._dwell > 0.0:
            self.body.command(0.0, self.body.heading)  # stop, keep facing
            self._track_grind(0.0)
            self._dwell -= dt
            if self._dwell <= 0.0:
                self._after_actions()
        elif self._order is not None:
            self._drive(dt)
        else:
            self.body.command(0.0, self.body.heading)  # stop, keep facing
            self._track_grind(0.0)
        self._emit_state(dt)

    def _drive(self, dt: float) -> None:
        order = self._order
        assert order is not None
        while self._node_index < len(order.nodes):
            node = order.nodes[self._node_index]
            if not self._standing_on(node):
                break
            self._snap(node)
            self._node_index += 1  # base node / already-visited: passed
            if node.actions:
                self._start_actions(node)
                return
        if self._node_index >= len(order.nodes):
            self._finish_order()
            return
        target = order.nodes[self._node_index].node_position
        assert target is not None, "planner must set nodePosition on every node"
        dx, dy = target.x - self.body.x, target.y - self.body.y
        dist = math.hypot(dx, dy)
        if dist <= REACH:
            node = order.nodes[self._node_index]
            self._snap(node)
            self._node_index += 1
            if node.actions:
                self._start_actions(node)
            elif self._node_index >= len(order.nodes):
                self._finish_order()
            return
        bearing = math.atan2(dy, dx)
        if abs(angle_diff(bearing, self.body.heading)) > ALIGNED:
            self.body.command(0.0, bearing)  # pivot in place at the world's rate
        else:
            self.body.command(SPEED, bearing)  # constant forward speed, no easing
        self._track_grind(dt)

    def _snap(self, node: OrderNode) -> None:
        if node.node_position is not None:
            self.body.x, self.body.y = node.node_position.x, node.node_position.y
            self.body.v = self.body.desired_v = 0.0  # rest exactly on the node

    def _finish_order(self) -> None:
        if self._order is not None and self._node_index > 0:
            self._last_known_node = self._order.nodes[self._node_index - 1].node_id
        self._order = None
        self.body.command(0.0, self.body.heading)  # stop, keep facing

    def _standing_on(self, node: OrderNode) -> bool:
        pos = node.node_position
        if pos is None:
            return True  # positional-less node: treat as passed
        return math.hypot(pos.x - self.body.x, pos.y - self.body.y) <= REACH

    def _track_grind(self, dt: float) -> None:
        """Pushing into a wall while driven: raise wallCollision after GRIND_LIMIT."""
        driving = abs(self.body.desired_v) > 0.05
        if self.body.contacts and driving:
            self._grind_time += dt
        else:
            self._grind_time = 0.0
        has = any(e.error_type == "wallCollision" for e in self._errors)
        if self._grind_time > GRIND_LIMIT and not has:
            self._errors.append(Error(
                error_type="wallCollision",
                error_description="pushing into warehouse wall",
                error_level="WARNING"))
        elif self._grind_time == 0.0 and has:
            self._errors = [e for e in self._errors if e.error_type != "wallCollision"]

    # --- actions ----------------------------------------------------------------
    def _start_actions(self, node: OrderNode) -> None:
        self.body.command(0.0, self.body.heading)  # stop, keep facing
        for a in node.actions:
            self._action_states.append(ActionState(
                action_id=a.action_id, action_type=a.action_type, action_status="RUNNING"))
        self._dwell = self._wait_duration(node.actions)
        if self._dwell <= 0.0:
            self._after_actions()

    @staticmethod
    def _wait_duration(actions: list[Action]) -> float:
        for a in actions:
            if a.action_type == WAIT:
                for p in a.action_parameters:
                    if p.key == "duration":
                        return max(0.0, float(p.value))
        return 0.0

    def _after_actions(self) -> None:
        for s in self._action_states:
            s.action_status = "FINISHED"
        self._action_states = []
        if self._order is not None and self._node_index >= len(self._order.nodes):
            self._finish_order()

    # --- state ----------------------------------------------------------------
    def status(self) -> str:
        if self._errors:
            return ERROR
        if any(s.action_status == "RUNNING" for s in self._action_states):
            return WAITING
        if self._order is not None:
            return MOVING
        return IDLE

    @property
    def last_node_id(self) -> str:
        if self._order is not None and self._node_index > 0:
            return self._order.nodes[self._node_index - 1].node_id
        return self._order.nodes[0].node_id if self._order else self._last_known_node

    def set_last_known_node(self, node_id: str) -> None:
        self._last_known_node = node_id

    def build_state(self) -> State:
        order = self._order
        remaining_nodes: list[OrderNode] = order.nodes[self._node_index:] if order else []
        remaining_edges: list[OrderEdge] = (
            [e for e in order.edges if e.sequence_id >= order.nodes[self._node_index].sequence_id]
            if order and self._node_index < len(order.nodes) else [])
        last_edge = ""
        if order and self._node_index > 0:
            passed = [e for e in order.edges
                      if e.end_node_id == order.nodes[self._node_index - 1].node_id]
            last_edge = passed[-1].edge_id if passed else ""
        return State(
            serial_number=self.serial,
            order_id=order.order_id if order else "",
            order_update_id=order.order_update_id if order else 0,
            last_node_id=self.last_node_id,
            last_edge_id=last_edge,
            node_states=remaining_nodes,
            edge_states=remaining_edges,
            action_states=[s.model_copy() for s in self._action_states],
            agv_position=AgvPosition(
                x=round(self.body.x, 4), y=round(self.body.y, 4),
                theta=round(self.body.heading, 4)),
            driving=bool(order) and self._dwell <= 0.0,
            paused=False,
            operating_mode="AUTOMATIC",
            errors=[e.model_copy() for e in self._errors],
        )

    def _emit_state(self, dt: float) -> None:
        self._state_timer -= dt
        if self._state_timer <= 0.0:
            self._state_timer = STATE_PERIOD
            self._sink(self.build_state())
