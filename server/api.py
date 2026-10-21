"""REST API: thin routes over module singletons (MAP, the memoized
dispatcher), no logic here."""
import os
import random

from fastapi import APIRouter, HTTPException
from pydantic import BaseModel, field_validator

from lib.models import ACTIONS, MapGraph, PathNotFound
from server.dispatcher import Dispatcher
from server.robots_factory import PodmanRobotFactory

router = APIRouter(prefix="/api")

MAP = MapGraph.load(os.environ.get("MAP_FILE", "map/normal.json"))

_NAME_PREFIXES = ["fuzzy", "shiny", "brave", "quick", "silent"]
_NAME_NOUNS = ["waffle", "pelican", "falcon", "tiger", "panda"]
_rng = random.Random()


class TaskIn(BaseModel):
    node: str
    action: str | None = None
    duration: float = 2.0
    priority: int = 0
    ref: list[str] = []  # predecessor task ids: all done before this one routes

    @field_validator("action")
    @classmethod
    def _valid_action(cls, v: str | None) -> str | None:
        if v is not None and v not in ACTIONS:
            raise ValueError(f"action must be one of {ACTIONS}")
        return v


class AutoIn(BaseModel):
    enabled: bool


class SpawnIn(BaseModel):
    node: str | None = None  # click-to-spawn: None = any free node


class RobotIn(BaseModel):
    serial: str | None = None
    node: str | None = None


class GotoIn(BaseModel):
    node: str


def _generate_name(d: Dispatcher) -> str:
    taken = set(d.serials())
    while True:
        name = f"{_rng.choice(_NAME_PREFIXES)}-{_rng.choice(_NAME_NOUNS)}-{_rng.randint(0, 99)}"
        if name not in taken:
            return name


@router.get("/map")
def get_map():
    return Dispatcher(MAP.name, map_graph=MAP).map.model_dump()


@router.get("/state")
def get_state():
    return Dispatcher(MAP.name, map_graph=MAP).snapshot()


@router.get("/stats")
def get_stats():
    return PodmanRobotFactory.stats()


@router.get("/queue")
def get_queue():
    return [t.model_dump(mode="json")
            for t in Dispatcher(MAP.name, map_graph=MAP).queued()]


@router.get("/tasks")
def get_tasks():
    return [t.model_dump(mode="json")
            for t in Dispatcher(MAP.name, map_graph=MAP).task_history()]


@router.post("/tasks", status_code=201)
def post_task(body: TaskIn):
    d = Dispatcher(MAP.name, map_graph=MAP)
    try:
        d.map.node(body.node)
    except KeyError:
        raise HTTPException(422, f"unknown node {body.node!r}") from None

    try:
        task = d.submit_task(body.node, body.priority, body.action,
                             body.duration, ref=body.ref)
    except ValueError as e:  # unknown dependency id
        raise HTTPException(422, str(e)) from None
    return task.model_dump(mode="json")


@router.delete("/queue/{task_id}", status_code=204)
def delete_queue(task_id: str):
    if not Dispatcher(MAP.name, map_graph=MAP).remove_queued(task_id):
        raise HTTPException(404, "no such queued task")


@router.post("/events/spawn", status_code=201)
def post_spawn_event(body: SpawnIn | None = None):
    d = Dispatcher(MAP.name, map_graph=MAP)
    node = body.node if body else None
    if node is not None:
        try:
            d.map.node(node)
        except KeyError:
            raise HTTPException(422, f"unknown node {node!r}") from None
    return d.spawn_random_event(node).model_dump(mode="json")


@router.post("/events/auto")
def post_auto(body: AutoIn):
    d = Dispatcher(MAP.name, map_graph=MAP)
    d.auto_events = body.enabled
    return {"autoEvents": d.auto_events}


@router.post("/robots", status_code=201)
def post_robot(body: RobotIn | None = None):
    d = Dispatcher(MAP.name, map_graph=MAP)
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
        PodmanRobotFactory(d, d.map, map_name=d.map.name).create(serial, node)
    except ValueError as e:
        raise HTTPException(409, str(e)) from None
    except RuntimeError as e:
        raise HTTPException(500, str(e)) from None
    return {"serial": serial, "node": node}


@router.delete("/robots/{serial}", status_code=204)
def delete_robot(serial: str):
    d = Dispatcher(MAP.name, map_graph=MAP)
    if serial not in d.serials():
        raise HTTPException(404, "no such robot")
    PodmanRobotFactory(d, d.map, map_name=d.map.name).destroy(serial)


@router.post("/robots/{serial}/goto", status_code=201)
def post_goto(serial: str, body: GotoIn):
    d = Dispatcher(MAP.name, map_graph=MAP)
    try:
        d.map.node(body.node)
    except KeyError:
        raise HTTPException(422, f"unknown node {body.node!r}") from None
    if serial not in d.serials():
        raise HTTPException(404, "no such robot")
    try:
        return d.goto(serial, body.node).model_dump(mode="json")
    except ValueError as e:  # busy robot
        raise HTTPException(409, str(e)) from None
    except PathNotFound:
        raise HTTPException(409, f"no free route {serial!r} -> {body.node!r}") from None


@router.post("/robots/{serial}/orders/cancel")
def post_cancel(serial: str):
    if not Dispatcher(MAP.name, map_graph=MAP).cancel_robot(serial):
        raise HTTPException(404, "robot has no active program")
    return {"cancelled": serial}
