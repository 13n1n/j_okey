"""REST API: thin routes over the dispatcher singleton, no logic here."""
from __future__ import annotations

import random

from fastapi import APIRouter, Depends, HTTPException, Request
from pydantic import BaseModel, field_validator

from lib.models import ACTIONS
from server.dispatcher import Dispatcher
from server.robots_factory import PodmanRobotFactory

router = APIRouter(prefix="/api")

_NAME_PREFIXES = ["fuzzy", "shiny", "brave", "quick", "silent"]
_NAME_NOUNS = ["waffle", "pelican", "falcon", "tiger", "panda"]
_rng = random.Random()


def dispatcher(request: Request) -> Dispatcher:
    return request.app.state.dispatcher


D = Depends(dispatcher)


def factory(request: Request) -> PodmanRobotFactory:
    return request.app.state.factory


class TaskIn(BaseModel):
    node: str
    action: str | None = None
    duration: float = 2.0
    priority: int = 0

    @field_validator("action")
    @classmethod
    def _valid_action(cls, v: str | None) -> str | None:
        if v is not None and v not in ACTIONS:
            raise ValueError(f"action must be one of {ACTIONS}")
        return v


class AutoIn(BaseModel):
    enabled: bool


class RobotIn(BaseModel):
    serial: str | None = None
    node: str | None = None


def _generate_name(d: Dispatcher) -> str:
    taken = set(d.serials())
    while True:
        name = f"{_rng.choice(_NAME_PREFIXES)}-{_rng.choice(_NAME_NOUNS)}-{_rng.randint(0, 99)}"
        if name not in taken:
            return name


@router.get("/map")
def get_map(d: Dispatcher = D):
    return d.map.model_dump()


@router.get("/state")
def get_state(d: Dispatcher = D):
    return d.snapshot()


@router.get("/queue")
def get_queue(d: Dispatcher = D):
    return [t.model_dump(mode="json") for t in d.queued()]


@router.get("/tasks")
def get_tasks(d: Dispatcher = D):
    return [t.model_dump(mode="json") for t in d.task_history()]


@router.post("/tasks", status_code=201)
def post_task(body: TaskIn, d: Dispatcher = D):
    try:
        d.map.node(body.node)
    except KeyError:
        raise HTTPException(422, f"unknown node {body.node!r}") from None
    return d.submit_task(body.node, body.priority, body.action, body.duration).model_dump(mode="json")


@router.delete("/queue/{task_id}", status_code=204)
def delete_queue(task_id: str, d: Dispatcher = D):
    if not d.remove_queued(task_id):
        raise HTTPException(404, "no such queued task")


@router.post("/events/spawn", status_code=201)
def post_spawn_event(d: Dispatcher = D):
    return d.spawn_random_event().model_dump(mode="json")


@router.post("/events/auto")
def post_auto(body: AutoIn, d: Dispatcher = D):
    d.auto_events = body.enabled
    return {"autoEvents": d.auto_events}


@router.post("/robots", status_code=201)
def post_robot(request: Request, body: RobotIn | None = None, d: Dispatcher = D):
    body = body or RobotIn()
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
    try:
        request.app.state.factory.create(serial, node)
    except ValueError as e:
        raise HTTPException(409, str(e)) from None
    except RuntimeError as e:
        raise HTTPException(500, str(e)) from None
    return {"serial": serial, "node": node}


@router.delete("/robots/{serial}", status_code=204)
def delete_robot(serial: str, request: Request, d: Dispatcher = D):
    if serial not in d.serials():
        raise HTTPException(404, "no such robot")
    request.app.state.factory.destroy(serial)


@router.post("/robots/{serial}/orders/cancel")
def post_cancel(serial: str, d: Dispatcher = D):
    if not d.cancel_robot(serial):
        raise HTTPException(404, "robot has no active program")
    return {"cancelled": serial}
