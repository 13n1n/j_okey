"""Pydantic domain models: warehouse map and dispatcher tasks."""
from __future__ import annotations

import uuid
from datetime import datetime, timezone
from pathlib import Path

from pydantic import BaseModel, Field, field_validator


class Bounds(BaseModel):
    x0: float
    y0: float
    x1: float
    y1: float


class Node(BaseModel):
    id: str
    x: float
    y: float
    type: str = "path"  # path | target | parking


def _edges_from_pairs(v: object) -> object:
    """Map file stores edges as ["a","b"] pairs; accept both forms."""
    if isinstance(v, list):
        return [{"start": e[0], "end": e[1]} if isinstance(e, (list, tuple)) else e for e in v]
    return v


class Edge(BaseModel):
    start: str
    end: str

    def pair(self) -> tuple[str, str]:
        return self.start, self.end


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
    priority: int = 0  # higher wins; FIFO within equal priority
    steps: list[TaskStep]
    status: str = "queued"  # queued | active | done | cancelled | failed
    created_at: datetime = Field(default_factory=lambda: datetime.now(timezone.utc))
    assigned_to: str | None = None

    def goal(self) -> str:
        return self.steps[-1].node if self.steps else ""
