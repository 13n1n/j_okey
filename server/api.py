"""REST API: thin routes over module singletons (MAP, the memoized
dispatcher), no logic here."""
import os
import random
import re
from pathlib import Path

from fastapi import APIRouter, HTTPException
from pydantic import BaseModel, Field, field_validator

from lib.models import ACTIONS, MapGraph, PathNotFound
from lib.rpc import Control, Say
from server.dispatcher import Dispatcher
from server.link_flapper import LinkFlapper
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


class SpawnIn(BaseModel):
    node: str | None = None  # click-to-spawn: None = any free node


class RobotIn(BaseModel):
    serial: str | None = None
    node: str | None = None


class GotoIn(BaseModel):
    node: str


class ControlIn(BaseModel):
    manual: bool | None = None  # mode switch when set
    move: int | None = Field(None, ge=-1, le=1)  # WASD linear direction
    turn: float | None = Field(None, ge=-45.0, le=45.0)  # deg step (5 from the UI)


class StuckIn(BaseModel):
    stuck: bool


class LinkIn(BaseModel):
    unstable: bool  # the iptables stream-flapping demo (stats tab checkbox)


class MapIn(BaseModel):
    name: str


class ConsoleIn(BaseModel):
    session: str
    line: str


def _generate_name(d: Dispatcher) -> str:
    taken = set(d.serials())
    while True:
        name = f"{_rng.choice(_NAME_PREFIXES)}-{_rng.choice(_NAME_NOUNS)}-{_rng.randint(0, 99)}"
        if name not in taken:
            return name


@router.get("/map")
def get_map():
    return Dispatcher(MAP.name, map_graph=MAP).map.model_dump()


@router.get("/maps")
def get_maps():
    return sorted(p.stem for p in Path("map").glob("*.json"))


@router.post("/map")
def post_map(body: MapIn):
    """Soft reload: sweep every robot pod, drop every memoized dispatcher
    (journal, queue and fleet die with them), rebind MAP. The fresh
    dispatcher realizes itself lazily on the next request."""
    global MAP
    if (not re.fullmatch(r"[A-Za-z0-9_-]+", body.name)
            or not Path(f"map/{body.name}.json").is_file()):
        raise HTTPException(422, f"unknown map {body.name!r}")
    d = Dispatcher(MAP.name, map_graph=MAP)
    try:
        d._client.disconnect()
        d._client.loop_stop()  # the old shared client dies with its dispatcher
    except Exception:  # noqa: BLE001 - a dead client must not block the switch
        pass
    LinkFlapper.stop_all()  # no pods left to flap
    PodmanRobotFactory.cleanup()
    Dispatcher._instances = {}
    MAP = MapGraph.load(f"map/{body.name}.json")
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


@router.post("/console")
def post_console(body: ConsoleIn):
    """One console input line -> {mode, output}; tape fetches finish
    asynchronously through GET /api/console/{session}."""
    d = Dispatcher(MAP.name, map_graph=MAP)
    if d.console is None:
        raise HTTPException(404, "no tape console on this map")
    return d.console.feed(body.session, body.line)


@router.get("/console/{session}")
def get_console(session: str):
    d = Dispatcher(MAP.name, map_graph=MAP)
    if d.console is None:
        raise HTTPException(404, "no tape console on this map")
    return d.console.poll(session)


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
    LinkFlapper.stop(serial)  # first: a still-flapped IP would leak its rule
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


@router.post("/robots/{serial}/control")
def post_control(serial: str, body: ControlIn):
    """WASD teleoperation: {manual} takes (idle robots only — 409 otherwise)
    or releases the robot; {move}/{turn} are motion setpoints, relayed only
    while under control."""
    d = Dispatcher(MAP.name, map_graph=MAP)
    robot = d.map.robots.get(serial)
    if robot is None:
        raise HTTPException(404, "no such robot")
    if body.manual is not None:
        try:  # busy (or already controlled: not idle -> 409) keeps its task
            d.take_control(serial) if body.manual else d.release_control(serial)
        except ValueError as e:
            raise HTTPException(409, str(e)) from None
        return {"manual": body.manual}
    if not robot.manual:
        raise HTTPException(409, "robot is not under manual control")
    robot.publish_control(Control(move=body.move, turn=body.turn))
    return {"serial": serial}


@router.post("/robots/{serial}/stuck")
def post_stuck(serial: str, body: StuckIn):
    """Operator-flagged jam (idle robots only — 409 otherwise, task kept):
    the robot is never assigned work or ordered aside; traffic routes
    around it. Unsticking has no conditions."""
    d = Dispatcher(MAP.name, map_graph=MAP)
    try:
        d.set_stuck(serial, body.stuck)
    except ValueError as e:
        code = 404 if "no such robot" in str(e) else 409
        raise HTTPException(code, str(e)) from None
    return {"stuck": body.stuck}


@router.post("/robots/{serial}/link")
def post_link(serial: str, body: LinkIn):
    """'Unstable link' demo: while on, the broker iptables-rejects the pod's
    TCP for LINK_FLAP_WINDOW_S of every LINK_FLAP_PERIOD_S — the fleet must
    reconnect robustly (persistent sessions, QoS 1)."""
    d = Dispatcher(MAP.name, map_graph=MAP)
    try:
        LinkFlapper(d).toggle(serial, body.unstable)
    except ValueError as e:
        raise HTTPException(404, str(e)) from None
    return {"unstable": body.unstable}


@router.post("/robots/{serial}/say")
def post_say(serial: str, body: Say):
    """Speech bubble over QoS 0: fire-and-forget — with the link flapping,
    the message may never arrive (that is the demo)."""
    d = Dispatcher(MAP.name, map_graph=MAP)
    try:
        d.say(serial, body.text)
    except ValueError as e:
        raise HTTPException(404, str(e)) from None
    return {"said": body.text}
