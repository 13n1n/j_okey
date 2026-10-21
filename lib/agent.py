"""RobotAgent: the operational layer — RPC program executor + drive policy.

Consumes a Program (flat parts: rotate / move / wait / grab / drop), steers
its physical Body via motion setpoints only (the world owns motion, walls
and the 160 deg/s pivot), and emits State at 15 Hz. grab and drop are timed
dwells. Works identically inside the local sim and the ROS2 node.

Node departures are gated: on accepting a program and on occupying a node
the robot holds (rotate/wait parts may still prepare) until the dispatcher
confirms the node it stands on.
"""
import math
from collections.abc import Callable

from lib.models import MapGraph
from lib.rpc import AgvPosition, Error, Program, State
from lib.world import Body, angle_diff

SPEED = 1.5  # m/s, constant, forward only
ALIGNED = math.radians(2.0)  # heading tolerance: rotate part considered done
REACH = 0.15  # m: move part target considered reached
STATE_PERIOD = 1.0 / 15.0  # s: state emission rate (>= 15 Hz telemetry)
GRIND_LIMIT = 0.5  # s of pushing into a wall before flagging an error

IDLE = "idle"
MOVING = "moving"
WAITING = "waiting"
ERROR = "error"


class RobotAgent:
    def __init__(self, serial: str, body: Body, map_graph: MapGraph,
                 state_sink: Callable[[State], None]):
        self.serial = serial
        self.body = body
        self.map = map_graph
        self._sink = state_sink
        self._program: Program | None = None
        self._part_index = 0
        self._rotate_to: float | None = None  # target heading of the current rotate
        self._blind_left: float | None = None  # move without node: meters left
        self._dwell = 0.0
        self._errors: list[Error] = []
        self._grind_time = 0.0
        self._state_timer = 0.0
        self._last_known_node = ""
        self._gate: str | None = None  # node held until dispatcher confirm

    # --- program intake -------------------------------------------------------
    def receive_program(self, serial: str, program: Program) -> None:
        self._reset()
        if program.parts:  # empty parts = cancel
            self._program = program
            self._gate = self._last_known_node or None  # departure needs confirm
        self._sink(self.build_state())  # report acceptance/cancellation immediately

    def on_confirm(self, node_id: str) -> None:
        """Dispatcher released the gate for `node_id`; stale ids ignored."""
        if self._gate == node_id:
            self._gate = None

    def _reset(self) -> None:
        self._program = None
        self._part_index = 0
        self._rotate_to = None
        self._blind_left = None
        self._dwell = 0.0
        self._errors = []
        self._grind_time = 0.0
        self._gate = None

    # --- simulation ----------------------------------------------------------
    def tick(self, dt: float) -> None:
        if self._dwell > 0.0:
            self.body.command(0.0, self.body.heading)
            self._track_grind(0.0)
            self._dwell -= dt
            if self._dwell <= 0.0:
                self._advance()
        elif self._program is not None:
            self._execute(dt)
        else:
            self.body.command(0.0, self.body.heading)
            self._track_grind(0.0)
        self._emit_state(dt)

    def _execute(self, dt: float) -> None:
        program = self._program
        assert program is not None
        while self._part_index < len(program.parts) and self._program is not None:
            part = program.parts[self._part_index]
            if part.op == "rotate":
                if not self._tick_rotate(part):
                    return  # still pivoting
            elif part.op == "move":
                if not self._tick_move(dt):
                    return  # still driving
            else:  # wait / grab / drop — all are timed dwells
                self._dwell = max(0.0, part.seconds or 0.0)
                self.body.command(0.0, self.body.heading)
                if self._dwell <= 0.0:
                    self._advance()
                return

    def _tick_rotate(self, part) -> bool:
        if self._rotate_to is None:
            self._rotate_to = (self.body.heading + math.radians(part.deg or 0.0)) % (2 * math.pi)
        if abs(angle_diff(self._rotate_to, self.body.heading)) > ALIGNED:
            self.body.command(0.0, self._rotate_to)
            self._track_grind(0.0)
            return False
        self.body.heading = self._rotate_to  # snap to the exact target
        self._rotate_to = None
        self._advance()
        return True

    def _tick_move(self, dt: float) -> bool:
        part = self._program.parts[self._part_index]  # type: ignore[union-attr]
        if self._gate is not None:  # holding a node: prepare only, no driving
            self.body.command(0.0, self.body.heading)
            self._track_grind(0.0)
            return False
        if part.node:
            try:
                n = self.map.node(part.node)
            except KeyError:
                self._advance()  # unknown node: skip the part, don't brick
                return True
            dist = math.hypot(n.x - self.body.x, n.y - self.body.y)
        else:  # blind move (no node id): dead-reckon the distance actually made good
            if self._blind_left is None:
                self._blind_left = part.meters or 0.0
            self._blind_left -= abs(self.body.v) * dt
            dist = self._blind_left
        if dist <= REACH:
            if part.node:
                n = self.map.node(part.node)
                self.body.x, self.body.y = n.x, n.y
                self.body.v = self.body.desired_v = 0.0
                self._last_known_node = part.node
                self._gate = part.node  # occupied: wait for dispatcher confirm
            self._blind_left = None
            self._advance()
            return True
        self.body.command(SPEED, self.body.heading)  # strictly forward
        self._track_grind(dt)
        return False

    def _advance(self) -> None:
        assert self._program is not None
        self._part_index += 1
        if self._part_index >= len(self._program.parts):
            self._program = None
            self._gate = None  # nothing left to gate
            self.body.command(0.0, self.body.heading)

    # --- wall grind ------------------------------------------------------------
    def _track_grind(self, dt: float) -> None:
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

    # --- state ----------------------------------------------------------------
    def status(self) -> str:
        if self._errors:
            return ERROR
        if self._dwell > 0.0:
            return WAITING
        if self._program is not None:
            return MOVING
        return IDLE

    @property
    def last_node_id(self) -> str:
        return self._last_known_node

    def set_last_known_node(self, node_id: str) -> None:
        self._last_known_node = node_id

    # --- persistence -----------------------------------------------------------
    def checkpoint(self) -> dict:
        """Execution state for RobotRuntime to persist across container restarts."""
        return {
            "program": self._program.model_dump_json() if self._program else "",
            "partIndex": self._part_index,
            "rotateTo": self._rotate_to,
            "blindLeft": self._blind_left,
            "dwell": self._dwell,
            "lastNode": self._last_known_node,
            "gate": self._gate,
        }

    def restore(self, checkpoint: dict) -> None:
        """Resume exactly where a previous process left off (container restart)."""
        program = checkpoint.get("program") or ""
        self._program = Program.model_validate_json(program) if program else None
        self._part_index = checkpoint.get("partIndex", 0)
        self._rotate_to = checkpoint.get("rotateTo")
        self._blind_left = checkpoint.get("blindLeft")
        self._dwell = checkpoint.get("dwell", 0.0)
        self._last_known_node = checkpoint.get("lastNode", "")
        self._gate = checkpoint.get("gate")

    def build_state(self) -> State:
        return State(
            serial_number=self.serial,
            program_id=self._program.program_id if self._program else "",
            part_index=self._part_index,
            last_node_id=self._last_known_node,
            agv_position=AgvPosition(
                x=round(self.body.x, 4), y=round(self.body.y, 4),
                theta=round(self.body.heading, 4)),
            driving=(self._program is not None and self._dwell <= 0.0),
            waiting=self._dwell > 0.0,
            gated=self._gate is not None,
            errors=[e.model_copy() for e in self._errors],
        )

    def _emit_state(self, dt: float) -> None:
        self._state_timer -= dt
        if self._state_timer <= 0.0:
            self._state_timer = STATE_PERIOD
            self._sink(self.build_state())
