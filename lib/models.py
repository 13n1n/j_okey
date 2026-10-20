"""Pydantic domain models: warehouse map and dispatcher tasks."""
import uuid
from datetime import datetime, timezone
from pathlib import Path
from typing import Literal

from pydantic import BaseModel, Field, field_validator

from .vda5050 import NodePosition


class Bounds(BaseModel):
    x0: float
    y0: float
    x1: float
    y1: float


class Node(BaseModel):
    id: str
    x: float
    y: float
    type: Literal["path", "target", "parking"] = "path"

    @property
    def position(self):
        return NodePosition(x=self.x, y=self.y)


def _edges_from_pairs(v: object) -> object:
    """Map file stores edges as ["a","b"] pairs; accept both forms."""
    if isinstance(v, list):
        return [{"start": e[0], "end": e[1]} if isinstance(e, (list, tuple)) else e for e in v]
    return v


class Edge(BaseModel):
    start: str
    end: str


class MapGraph(BaseModel):
    name: str
    bounds: Bounds
    nodes: list[Node]
    edges: list[Edge]

    @field_validator("edges", mode="before")
    @classmethod
    def _coerce_edges(cls, v: object) -> object:
        return _edges_from_pairs(v)

    @classmethod
    def load(cls, path: str | Path) -> "MapGraph":
        return cls.model_validate_json(Path(path).read_text())

    def node(self, node_id: str) -> Node:
        by_id = {n.id: n for n in self.nodes}
        if node_id not in by_id:
            raise KeyError(f"unknown node {node_id!r}")
        return by_id[node_id]

    def parking_ids(self) -> list[str]:
        return [n.id for n in self.nodes if n.type == "parking"]

    def neighbors(self) -> dict[str, list[str]]:
        adj: dict[str, list[str]] = {n.id: [] for n in self.nodes}
        for e in self.edges:
            adj[e.start].append(e.end)
            adj[e.end].append(e.start)
        return adj


WAIT = "wait"
PICK = "pick"
DROP = "drop"
ACTIONS = (WAIT, PICK, DROP)


class TaskStep(BaseModel):
    """One visit: drive to `node`, optionally run an action there."""

    node: str
    action: str | None = None  # wait | pick | drop
    duration: float = 2.0  # seconds, used by `wait`


class Task(BaseModel):
    id: str = Field(default_factory=lambda: uuid.uuid4().hex[:8])
    seq: int = 0  # submission order; set by the dispatcher
    priority: int = 0  # higher wins; FIFO within equal priority
    steps: list[TaskStep]
    status: Literal["queued", "active", "done", "cancelled", "failed"] = "queued"
    created_at: datetime = Field(default_factory=lambda: datetime.now(timezone.utc))
    assigned_to: str | None = None

    def __lt__(self, other: "Task") -> bool:
        """Dispatch order: highest priority first, then FIFO (seq)."""
        return (-self.priority, self.seq) < (-other.priority, other.seq)
