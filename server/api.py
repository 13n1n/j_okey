"""REST API: thin routes over the dispatcher singleton, no logic here."""
from __future__ import annotations

import random

from fastapi import APIRouter, HTTPException, Request
from pydantic import BaseModel, field_validator

from sim.dispatcher import get_dispatcher
from sim.models import ACTIONS, TaskStep

router = APIRouter(prefix="/api")

_NAME_PREFIXES = ["fuzzy", "shiny", "brave", "quick", "silent"]
_NAME_NOUNS = ["waffle", "pelican", "falcon", "tiger", "panda"]
_rng = random.Random()


class StepIn(BaseModel):
    node: str
    action: str | None = None
    duration: float = 2.0

    @field_validator("action")
    @classmethod
    def _valid_action(cls, v: str | None) -> str | None:
        if v is not None and v not in ACTIONS:
            raise ValueError(f"action must be one of {ACTIONS}")
        return v


class TaskIn(BaseModel):
    steps: list[StepIn]
    priority: int = 0


class PriorityIn(BaseModel):
    priority: int


class AutoIn(BaseModel):
    enabled: bool


class RobotIn(BaseModel):
    serial: str | None = None
    node: str | None = None


def _generate_name(d) -> str:
    taken = set(d.serials())
    while True:
        name = f"{_rng.choice(_NAME_PREFIXES)}-{_rng.choice(_NAME_NOUNS)}-{_rng.randint(0, 99)}"
        if name not in taken:
            return name


@router.get("/map")
def get_map():
    return get_dispatcher().map.model_dump()


@router.get("/state")
def get_state():
    return get_dispatcher().snapshot()


@router.get("/queue")
def get_queue():
    return [t.model_dump(mode="json") for t in get_dispatcher().queue()]


@router.get("/tasks")
def get_tasks():
    return [t.model_dump(mode="json") for t in get_dispatcher().task_history()]


@router.post("/tasks", status_code=201)
def post_task(body: TaskIn):
    d = get_dispatcher()
    if not body.steps:
        raise HTTPException(422, "task needs at least one step")
    for s in body.steps:
        try:
            d.map.node(s.node)
        except KeyError:
            raise HTTPException(422, f"unknown node {s.node!r}") from None
    return d.submit_task([TaskStep(**s.model_dump()) for s in body.steps], body.priority).model_dump(mode="json")


@router.patch("/queue/{task_id}")
def patch_queue(task_id: str, body: PriorityIn):
    task = get_dispatcher().reprioritize(task_id, body.priority)
    if task is None:
        raise HTTPException(404, "no such queued task")
    return task.model_dump(mode="json")


@router.delete("/queue/{task_id}", status_code=204)
def delete_queue(task_id: str):
    if not get_dispatcher().remove_queued(task_id):
        raise HTTPException(404, "no such queued task")


@router.post("/events/spawn", status_code=201)
def post_spawn_event():
    return get_dispatcher().spawn_random_event().model_dump(mode="json")


@router.post("/events/auto")
def post_auto(body: AutoIn):
    d = get_dispatcher()
    d.auto_events = body.enabled
    return {"autoEvents": d.auto_events}


@router.post("/robots", status_code=201)
def post_robot(request: Request, body: RobotIn | None = None):
    body = body or RobotIn()
    d = get_dispatcher()
    serial = body.serial or _generate_name(d)
    if body.node is None:
        occupied = {r["lastNodeId"] for r in d.snapshot()["robots"]}
        free = [p for p in d.map.parking_ids() if p not in occupied]
        if not free:
            raise HTTPException(409, "no free parking node")
        node = free[_rng.randrange(len(free))]
    else:
        node = body.node
        try:
            d.map.node(node)
        except KeyError:
            raise HTTPException(422, f"unknown node {node!r}") from None
    factory = request.app.state.factory
    try:
        factory.create(serial, node)
    except ValueError as e:
        raise HTTPException(409, str(e)) from None
    except RuntimeError as e:
        raise HTTPException(500, str(e)) from None
    return {"serial": serial, "node": node}


@router.post("/robots/{serial}/orders/cancel")
def post_cancel(serial: str):
    if not get_dispatcher().cancel_robot(serial):
        raise HTTPException(404, "robot has no active order")
    return {"cancelled": serial}
