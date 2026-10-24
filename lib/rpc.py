"""Wire protocol between dispatcher and robots (MQTT, JSON, camelCase).

Program: RPC-style flat execution plan — rotate, move forward, wait/grab/drop.
grab and drop are simulated by the robot as timed dwells. An empty parts
list cancels whatever the robot is doing.

Confirm: dispatcher -> robot release of a node departure — after occupying
a node (or accepting a program) the robot holds, may still prepare
(rotate/wait), and drives on only once confirmed.

Control: dispatcher -> robot WASD teleoperation (mode switch + motion
setpoints), on <topic>/control.

Say: dispatcher -> robot speech bubble, on <topic>/say at QoS 0.

State: telemetry flowing back to the dispatcher.
"""
from typing import Literal

from pydantic import BaseModel, ConfigDict, Field


def _camel(s: str) -> str:
    head, *rest = s.split("_")
    return head + "".join(w.capitalize() for w in rest)


class WireModel(BaseModel):
    """Base: pythonic snake_case fields, camelCase on the wire."""

    model_config = ConfigDict(alias_generator=_camel, populate_by_name=True)

    def wire(self) -> dict:
        return self.model_dump(by_alias=True, exclude_none=True)


class Part(WireModel):
    op: Literal["rotate", "move", "wait", "grab", "drop"]
    deg: float | None = None  # rotate: signed degrees
    meters: float | None = None  # move: forward distance
    node: str | None = None  # move: target node id (snap + reporting)
    seconds: float | None = None  # wait/grab/drop: dwell time


class Program(WireModel):
    program_id: str
    priority: int = 0
    serial_number: str = ""
    parts: list[Part] = Field(default_factory=list)  # empty = cancel

    def route(self) -> list[str]:
        """Node ids of the move parts, in execution order."""
        return [p.node for p in self.parts if p.op == "move" and p.node]

    def dwell_part(self) -> Part | None:
        """The trailing wait/grab/drop part, if any."""
        if self.parts and self.parts[-1].op in ("wait", "grab", "drop"):
            return self.parts[-1]
        return None


class Say(WireModel):
    """Dispatcher -> robot one-liner, published at QoS 0 (fire-and-forget:
    a message lost to a flapping link is lost — the point of the demo).
    The robot holds the text as its speech bubble for a few seconds."""
    text: str = Field(min_length=1, max_length=100)


class Confirm(WireModel):
    node_id: str  # the node the robot occupies; stale confirms are ignored


class Control(WireModel):
    """Manual (WASD) teleoperation. `manual` switches the mode (entering
    clears whatever program is running); `move` (-1/0/1) and `turn` (signed
    degrees, one small step per message) are setpoints, honored in manual
    mode only."""
    manual: bool | None = None
    move: int | None = None
    turn: float | None = None


class AgvPosition(WireModel):
    x: float
    y: float
    theta: float
    map_id: str = "warehouse"
    localized: bool = True


class Error(WireModel):
    error_type: str
    error_description: str = ""
    error_level: str = "WARNING"


class State(WireModel):
    serial_number: str
    program_id: str = ""
    part_index: int = 0
    last_node_id: str = ""
    agv_position: AgvPosition | None = None
    driving: bool = False
    waiting: bool = False  # a wait/grab/drop dwell is running
    gated: bool = False  # holding at last_node_id until a dispatcher confirm
    manual: bool = False  # teleoperated: the dispatcher must not touch it
    saying: str | None = None  # speech bubble text, until it expires
    errors: list[Error] = Field(default_factory=list)
