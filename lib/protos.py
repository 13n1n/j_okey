"""Structural types for objects lib cannot import (server.Robot et al.)."""
from __future__ import annotations

from typing import Protocol, runtime_checkable

from lib.rpc import Program, State


@runtime_checkable  # pydantic isinstance-validates the dict values
class RoboProto(Protocol):
    """What the dispatcher needs from a fleet member; server.robot.Robot
    satisfies it structurally (no inheritance)."""
    serial: str
    state: State
    program: Program | None
    task_id: str | None

    def apply(self, state: State) -> None: ...
    def connected(self) -> bool: ...
    def idle(self) -> bool: ...
    @property
    def status(self) -> str: ...
    def remaining_route(self) -> tuple[list[str], list[str]]: ...
    def publish_program(self, program: Program) -> None: ...
    def close(self) -> None: ...
