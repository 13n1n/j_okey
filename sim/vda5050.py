"""VDA5050 2.0 message subset (pydantic, camelCase JSON per the spec)."""
from __future__ import annotations

import itertools
from datetime import datetime, timezone
from typing import Any

from pydantic import BaseModel, ConfigDict, Field

_ids = itertools.count(1)


def _camnel(s: str) -> str:
    head, *rest = s.split("_")
    return head + "".join(w.capitalize() for w in rest)


class VdaModel(BaseModel):
    """Base: pythonic snake_case fields, camelCase on the wire."""

    model_config = ConfigDict(alias_generator=_camnel, populate_by_name=True)

    def wire(self) -> dict[str, Any]:
        return self.model_dump(by_alias=True, exclude_none=True)


class Header(VdaModel):
    header_id: int = Field(default_factory=lambda: next(_ids))
    timestamp: str = Field(default_factory=lambda: datetime.now(timezone.utc).isoformat())
    version: str = "2.0"
    manufacturer: str = "j-okey"
    serial_number: str = ""


class ActionParameter(VdaModel):
    key: str
    value: Any


class Action(VdaModel):
    action_id: str
    action_type: str  # wait | pick | drop (custom actions allowed by spec)
    blocking_type: str = "SOFT"  # SOFT | HARD
    action_parameters: list[ActionParameter] = Field(default_factory=list)


class NodePosition(VdaModel):
    x: float
    y: float
    map_id: str = "warehouse"
    allowed_theta: list[float] = Field(default_factory=list)


class OrderNode(VdaModel):
    node_id: str
    sequence_id: int
    node_description: str = ""
    released: bool = True
    actions: list[Action] = Field(default_factory=list)
    node_position: NodePosition | None = None


class OrderEdge(VdaModel):
    edge_id: str
    sequence_id: int
    start_node_id: str
    end_node_id: str
    released: bool = True
    max_speed: float = 1.0


class Order(Header):
    order_id: str
    order_update_id: int = 0
    priority: int = 0
    nodes: list[OrderNode] = Field(default_factory=list)  # empty = cancel
    edges: list[OrderEdge] = Field(default_factory=list)

    def route(self) -> list[str]:
        return [n.node_id for n in self.nodes]

    def action_nodes(self) -> list[str]:
        return [n.node_id for n in self.nodes if n.actions]


class Error(VdaModel):
    error_type: str
    error_description: str = ""
    error_level: str = "WARNING"


class ActionState(VdaModel):
    action_id: str
    action_type: str
    action_status: str  # WAITING | RUNNING | FINISHED | FAILED


class AgvPosition(VdaModel):
    x: float
    y: float
    theta: float
    map_id: str = "warehouse"
    localized: bool = True


class State(Header):
    order_id: str = ""
    order_update_id: int = 0
    sequence_id: int = 0
    last_node_id: str = ""
    last_edge_id: str = ""
    node_states: list[OrderNode] = Field(default_factory=list)  # remaining nodes
    edge_states: list[OrderEdge] = Field(default_factory=list)  # remaining edges
    action_states: list[ActionState] = Field(default_factory=list)
    agv_position: AgvPosition | None = None
    operating_mode: str = "AUTOMATIC"  # AUTOMATIC | MANUAL | SERVICE...
    paused: bool = False
    driving: bool = False
    errors: list[Error] = Field(default_factory=list)
