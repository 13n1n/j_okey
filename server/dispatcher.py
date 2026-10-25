"""Dispatcher: part of the web server, a memoized singleton managing all
robots and the prioritized task list. Robots live elsewhere (ROS2 pods)
and report over MQTT; this class only sends programs and tracks the last
State each robot reported (the fleet itself lives on the map: map.robots).

Assignment is event-driven and runs on every incoming State (the tick):
each idle robot scans the ready tasks in dispatch order (priority desc,
FIFO within a priority) and takes the first one it can route, so as many
tasks activate per tick as there are idle robots — a task one robot
cannot route simply waits for the next robot's scan instead of blocking
the rest. Tasks may depend on older tasks (`ref`): they route only once
every dependency is done and inherit failed/cancelled from them. Every
task ever submitted lives in the journal; the ready list is derived from
it, there is no separate queue structure.

Node departures are a confirm handshake: robots hold each node they occupy
until released; the dispatcher confirms free hops, flashes a recompiled
route around new blockages, or lets the robot hold until traffic clears.
Two watchdogs keep the fleet live: a task the robot never echoed is
requeued after ACCEPT_GRACE (lost program publish), and a gated robot
stuck HOLD_GRACE on the same blocked hop requeues its task (deadlock
escape, e.g. a head-on pair on a tree-shaped map).

No persistent state: everything lives in RAM. Only robots registered via
the API are tracked — State messages from unknown serials are ignored, so
no ghosts survive a server restart.
"""
from collections.abc import Sequence
import itertools
import math
import os
import random
import threading
import time

from lib.models import ACTIONS, Edge, MapGraph, PathNotFound, Task
from lib.rpc import Control, Part, Program, Say, State
from lib.singleton import PyMemoizedSafe
from lib.world import angle_diff
from server.console import ConsoleService
from server.robot import Robot
from server.tapes import TapeStore
from server.transport import connect_broker

AT_NODE = 0.35  # m: farther from the last node = offroad (rejoin via nearest edge)
MIN_HOP = 0.05  # m: blind moves shorter than this are not worth a part
ACCEPT_GRACE = 1.0  # s active without a program echo -> requeue (lost program)
HOLD_GRACE = 20.0  # s gated on the same blocked hop -> requeue (deadlock escape)


class Dispatcher(metaclass=PyMemoizedSafe):
    def __init__(self, name: str = "default", *, map_graph: MapGraph = None) -> None:
        self.name = name
        self.map = map_graph
        self._client = connect_broker(os.environ.get("MQTT_HOST", "mosquitto"))
        self.journal: dict[str, Task] = {}  # every task ever submitted (id -> Task)
        self._seq = itertools.count()  # submission order, for FIFO within a priority
        self._active_task_id: str | None = None  # latest activated: display only
        self._rng = random.Random()
        self._lock = threading.RLock()
        # tape console (only recorder+shelf maps, e.g. `archive`): the store
        # reacts to task completions through on_task_done callbacks
        self.on_task_done: list = []
        types = {n.type for n in self.map.nodes}
        self.tapes: TapeStore | None = None
        self.console: ConsoleService | None = None
        if "recorder" in types and "shelf" in types:
            self.tapes = TapeStore(self)
            self.console = ConsoleService(self)

    # --- robots ---------------------------------------------------------------
    def register(self, serial: str, node_id: str) -> Robot:
        """Track a robot (e.g. a freshly spawned container) before its first
        State; it shows as offline until telemetry arrives. Subscribes its
        own MQTT wire inside Robot."""
        with self._lock:
            if serial in self.map.robots:
                raise ValueError(f"robot {serial!r} already exists")
            node = self.map.node(node_id)
            robot = Robot(serial, node_id, node.x, node.y, self._client, self._on_state)
            self.map.robots[serial] = robot
            return robot

    def remove_robot(self, serial: str) -> bool:
        """Forget a robot and drop its MQTT wire; the container teardown is
        the factory's job."""
        with self._lock:
            robot = self.map.robots.get(serial)
            if robot is None:
                return False
            self._drop_robot_task(robot)  # its in-flight task dies with it
            for task in self.journal.values():
                if task.preferred == serial and task.status == "queued":
                    self._settle(task, "cancelled")  # orphaned directed order
            del self.map.robots[serial]  # before the publish below: its cancel
            # echo reenters _on_state, and a robot still in the fleet would
            # leave with a freshly assigned ghost task
            robot.publish_program(Program(program_id="", serial_number=serial))
            robot.close()
            return True

    def serials(self) -> list[str]:
        return sorted(self.map.robots)

    def _on_state(self, serial: str, state: State) -> None:
        with self._lock:
            robot = self.map.robots.get(serial)
            if robot is None:
                return  # unknown serial (server restarted, container left over): ignore
            prev_program = robot.state.program_id
            robot.apply(state)
            if prev_program and not state.program_id:  # program finished or cancelled
                task = self.journal.get(robot.task_id or "")
                if task is not None and task.status == "active":
                    task.status = "done"
                    self._notify(task)
                robot.task_id = None
                robot.program = None
                robot.hold_since, robot.hold_next = 0.0, None
                if task is not None and self._active_task_id == task.id:
                    self._active_task_id = None
            if state.gated and state.program_id and robot.program is not None:
                self._resolve_gate(robot)  # confirm-or-reroute the held node
            if not state.program_id:  # robot is idle: maybe hand it work
                self._recover_unaccepted(robot)
                self._assign()

    # --- tasks ------------------------------------------------------------------
    def submit_task(self, node: str, priority: int = 0,
                    action: str | None = None, duration: float = 2.0,
                    ref: list[str] | None = None) -> Task:
        """New task -> journal (the ready list is derived). `ref` are
        predecessor task ids; each must already be in the journal (which
        makes dependency cycles impossible: deps always point at older
        tasks)."""
        with self._lock:
            refs = []
            for task_id in ref or []:
                try:
                    refs.append(self.journal[task_id])
                except KeyError:
                    raise ValueError(f"unknown dependency {task_id!r}") from None
            task = Task(node=node, priority=priority, seq=next(self._seq),
                        action=action, duration=duration, ref=refs)
            self.journal[task.id] = task
            self._assign()
        return task

    def spawn_random_event(self, node: str | None = None) -> Task:
        target = node
        if target is None:  # dark factory: any free node
            busy = self.map.busy_nodes()
            free = [n for n in self.map.nodes if n.id not in busy]
            target = self._rng.choice(free or self.map.nodes).id
        return self.submit_task(
            target,
            priority=self._rng.randint(0, 3),
            action="wait",
            duration=round(self._rng.uniform(1.0, 3.0), 1),
        )

    def queued(self) -> list[Task]:
        """Dispatch order: priority desc, FIFO within a priority."""
        with self._lock:
            return sorted(t for t in self.journal.values() if t.status == "queued")

    def remove_queued(self, task_id: str) -> bool:
        with self._lock:
            task = self.journal.get(task_id)
            if task is not None and task.status == "queued":
                self._settle(task, "cancelled")
                return True
            return False

    def cancel_robot(self, serial: str) -> bool:
        with self._lock:
            robot = self.map.robots.get(serial)
            if robot is None or not robot.state.program_id:
                return False
            self._drop_robot_task(robot)  # first: the cancel echo below must
            # not mark the task done nor reassign anything mid-cancel
            robot.publish_program(Program(program_id="", serial_number=serial))
            return True

    def _drop_robot_task(self, robot: Robot) -> None:
        """Forget the robot's in-flight order and cancel it — whatever slot
        it is in (give-way orders and every concurrent active alike)."""
        task = self.journal.get(robot.task_id or "")
        robot.task_id = None
        robot.program = None
        robot.hold_since, robot.hold_next = 0.0, None
        if task is not None and task.status == "active":
            self._settle(task, "cancelled")

    def _settle(self, task: Task, status: str) -> None:
        """Task settled (cancelled/failed): flip the status, clear the
        display slot if it points here, settle dependents, wake listeners."""
        task.status = status
        if self._active_task_id == task.id:
            self._active_task_id = None
        self._propagate(task, status)
        self._notify(task)

    # --- manual control ---------------------------------------------------------
    def take_control(self, serial: str) -> Robot:
        """WASD teleoperation, idle robots only: the robot turns into a
        stuck-like obstacle — dispatch never assigns it work or orders it
        aside. Refuses non-idle robots (ValueError): busy ones keep their
        task, and an already-controlled one (manual -> not idle) blocks a
        second operator."""
        with self._lock:
            robot = self.map.robots.get(serial)
            if robot is None:
                raise ValueError(f"no such robot {serial!r}")
            if not robot.idle():
                raise ValueError(f"robot {serial!r} is busy")
            robot.manual = True  # first: closes the idle race with _assign
            robot.publish_control(Control(manual=True))
            return robot

    def release_control(self, serial: str) -> Robot:
        """Back to the fleet: the robot idles and is assignable again."""
        with self._lock:
            robot = self.map.robots.get(serial)
            if robot is None:
                raise ValueError(f"no such robot {serial!r}")
            robot.manual = False
            robot.publish_control(Control(manual=False))
            return robot

    def set_stuck(self, serial: str, stuck: bool) -> Robot:
        """Operator-flagged jam (the red inspector button): the robot turns
        into a stuck-like obstacle — dispatch never assigns it work or
        orders it aside, traffic routes around its node. Idle robots only
        (ValueError otherwise): a busy one keeps its task, exactly like
        take_control; unsticking needs no conditions at all."""
        with self._lock:
            robot = self.map.robots.get(serial)
            if robot is None:
                raise ValueError(f"no such robot {serial!r}")
            if stuck and not robot.idle():
                raise ValueError(f"robot {serial!r} is busy")
            robot.stuck = stuck
            return robot

    def say(self, serial: str, text: str) -> Robot:
        """Speech bubble, QoS 0 fire-and-forget down the wire: a flapping
        link eats it — the point of the demo. The robot echoes the bubble
        back with its telemetry until it fades."""
        with self._lock:
            robot = self.map.robots.get(serial)
            if robot is None:
                raise ValueError(f"no such robot {serial!r}")
            robot.publish_say(Say(text=text))
            return robot

    def _recover_unaccepted(self, robot: Robot) -> None:
        """A task the robot never echoed (lost program publish, or a missed
        completion transition) would keep it non-idle forever while the UI
        shows 'idle': past ACCEPT_GRACE the task goes back to the queue and
        the robot is assignable again."""
        if (robot.task_id is None or robot.state.program_id
                or time.monotonic() - robot.assigned_at <= ACCEPT_GRACE):
            return
        task = self.journal.get(robot.task_id)
        robot.task_id = None
        robot.program = None
        if task is not None and task.status == "active":
            task.status = "queued"
            task.assigned_to = None
            if self._active_task_id == task.id:
                self._active_task_id = None

    def _notify(self, task: Task) -> None:
        """Task settled (done/cancelled/failed): wake the listeners (the
        tape console advances its fetch missions). A broken listener must
        not kill the wire loop."""
        for callback in self.on_task_done:
            try:
                callback(task)
            except Exception:  # noqa: BLE001
                pass

    def _propagate(self, task: Task, status: str) -> None:
        """State inheritance: a failed/cancelled task settles its dependents
        (transitively). Only queued tasks inherit."""
        stack = [task]
        while stack:
            settled = stack.pop()
            for other in self.journal.values():
                if other.status == "queued" and any(d.id == settled.id for d in other.ref):
                    other.status = status
                    self._notify(other)
                    stack.append(other)

    def task_history(self) -> list[Task]:
        with self._lock:
            return sorted(self.journal.values(), key=lambda t: t.created_at)

    # --- compilation ---------------------------------------------------------------
    def _compile(self, task: Task, serial: str, start_node: str, heading: float,
                 position: tuple[float, float] | None = None) -> Program:
        """Route -> flat RPC parts: rotate + move per hop, dwell at the goal.
        An empty route (goal == current node) is the stay move: a 1 s wait.
        An offroad `position` (farther than AT_NODE from `start_node`) first
        rejoins the graph through the nearest edge with a free endpoint.
        shortcut: assumes unit axis-aligned edges (true for all shipped maps)."""
        parts: list[Part] = []
        heading %= 2 * math.pi
        if position is not None:
            node = self.map.node(start_node)
            if math.hypot(position[0] - node.x, position[1] - node.y) > AT_NODE:
                start_node, parts, heading = self._rejoin(position, heading, serial)
        prev = start_node
        for node_id in self.map.shortest_path(start_node, task.node,
                                              exclude_serial=serial)[1:]:
            nxt = self.map.node(node_id)
            bearing = math.atan2(nxt.y - self.map.node(prev).y, nxt.x - self.map.node(prev).x)
            deg = math.degrees(angle_diff(bearing, heading))
            if abs(deg) > 0.5:
                parts.append(Part(op="rotate", deg=round(deg)))
            parts.append(Part(op="move", meters=1.0, node=node_id))
            heading = bearing
            prev = node_id
        if not parts:
            parts.append(Part(op="wait", seconds=1.0))  # stay on the node
        if task.action in ACTIONS:
            parts.append(Part(op=task.action, seconds=task.duration))
        return Program(program_id=task.id, priority=task.priority,
                       serial_number=serial, parts=parts)

    def _rejoin(self, position: tuple[float, float], heading: float,
                serial: str) -> tuple[str, list[Part], float]:
        """Offroad robot -> graph: rotate + blind move orthogonal onto the
        nearest edge with a free endpoint, then rotate + move along that
        edge to the free endpoint nearest the landing point — the route
        search starts there. No free endpoint anywhere -> PathNotFound
        (the task stays queued until traffic clears)."""
        busy = self.map.busy_nodes(exclude_serial=serial)
        found = self.map.nearest_edge(*position, blocked_nodes=busy)
        if found is None:
            raise PathNotFound(f"offroad {serial!r}: no edge with a free endpoint")
        edge, (px, py), dist = found
        ends = sorted((edge.start, edge.end),
                      key=lambda n: (n.x - px) ** 2 + (n.y - py) ** 2)
        entry = ends[1] if ends[0].id in busy else ends[0]
        parts: list[Part] = []

        def face(bearing: float, heading: float) -> float:
            deg = math.degrees(angle_diff(bearing, heading))
            if abs(deg) > 0.5:
                parts.append(Part(op="rotate", deg=round(deg)))
            return bearing

        if dist > MIN_HOP:  # orthogonal hop onto the edge (skip when on it)
            heading = face(math.atan2(py - position[1], px - position[0]), heading)
            parts.append(Part(op="move", meters=round(dist, 2)))
        heading = face(math.atan2(entry.y - py, entry.x - px), heading)
        parts.append(Part(op="move", meters=1.0, node=entry.id))
        return entry.id, parts, heading

    # --- confirm handshake ----------------------------------------------------------
    def _resolve_gate(self, robot: Robot) -> None:
        """A robot holding a node waits for us. Next hop free -> confirm the
        departure; blocked -> flash a recompiled route (receipt resets the
        robot's gate); stuck HOLD_GRACE on the same blocked hop -> requeue
        the task (deadlock escape, e.g. a head-on pair on a tree); otherwise
        hold (retried on every incoming state, so a freed blocker releases
        the robot by itself)."""
        node = robot.state.last_node_id
        nxt = next((p.node for p in robot.program.parts[robot.state.part_index:]
                    if p.op == "move" and p.node), None)
        if nxt is None or nxt not in self.map.busy_nodes(exclude_serial=robot.serial):
            robot.hold_since, robot.hold_next = 0.0, None
            if nxt is not None:
                robot.publish_confirm(node)  # next hop free: departure released
            return  # dwell / finish at the goal: nothing to gate
        task = self.journal.get(robot.task_id or "")
        if task is None:
            robot.hold_since, robot.hold_next = 0.0, None
            robot.publish_confirm(node)  # no task bookkeeping: just let it go
            return
        now = time.monotonic()
        if nxt != robot.hold_next:
            robot.hold_next, robot.hold_since = nxt, now  # first sight of this block
        elif (task.status == "active" and now - robot.hold_since >= HOLD_GRACE):
            task.status, task.assigned_to = "queued", None
            robot.task_id = None
            robot.program = None
            robot.hold_since, robot.hold_next = 0.0, None
            if self._active_task_id == task.id:
                self._active_task_id = None
            robot.publish_program(Program(program_id="", serial_number=robot.serial))
            self._assign()  # freed robot + requeued task: redispatch at once
            return
        heading = robot.state.agv_position.theta if robot.state.agv_position else 0.0
        try:
            program = self._compile(task, robot.serial, node, heading)
        except PathNotFound as exc:
            self._clear_nearest_idle_blocker(exc.blockers, robot, goal=task.node)
            return  # nowhere to go: hold; the cleared blocker releases us
        if program.parts != robot.program.parts:
            robot.program = program
            robot.publish_program(program)

    # --- directed orders ---------------------------------------------------------
    def goto(self, serial: str, node_id: str) -> Task:
        """Direct order: this robot, this node, right now (UI node click
        with a robot selected). Raises ValueError when the robot is unknown
        or not idle. A blocked path gives way first — idle blockers are
        ordered aside and the request queues until the path frees; with no
        idle blocker to clear, PathNotFound re-raises (409 at the API)."""
        with self._lock:
            robot = self.map.robots.get(serial)
            if robot is None:
                raise ValueError(f"no such robot {serial!r}")
            if not robot.idle():
                raise ValueError(f"robot {serial!r} is busy")
            try:
                return self._direct_order(robot, node_id)
            except PathNotFound as exc:
                if not any(r.idle() for r in exc.blockers):
                    raise  # nobody can clear the path: genuinely stuck
                self._clear_nearest_idle_blocker(exc.blockers, robot,
                                                 goal=node_id)
                task = Task(node=node_id, seq=next(self._seq),
                            preferred=serial)  # never stolen by another robot
                self.journal[task.id] = task
                return task  # queued: activates once the blocker has moved

    def _direct_order(self, robot: Robot, node_id: str) -> Task:
        """Strict direct order: compile + activate, no fallback (give-way
        internal path)."""
        task = Task(node=node_id, seq=next(self._seq))
        start = robot.state.last_node_id or self.map.parking_ids()[0]
        pos = robot.state.agv_position
        heading = pos.theta if pos else 0.0
        program = self._compile(task, robot.serial, start, heading,
                                (pos.x, pos.y) if pos else None)
        self._activate(robot, task, program)
        return task

    def _activate(self, robot: Robot, task: Task, program: Program) -> None:
        self.journal[task.id] = task
        task.status = "active"
        task.assigned_to = robot.serial
        robot.program = program
        robot.task_id = task.id
        robot.assigned_at = time.monotonic()
        robot.hold_since, robot.hold_next = 0.0, None
        self._active_task_id = task.id
        robot.publish_program(program)

    def _clear_nearest_idle_blocker(self, blockers: Sequence[Robot], requester: Robot,
                                    goal: str | None = None) -> None:
        """Give way: the nearest idle blocker on a blocked path is ordered
        (goto) to a free adjacent node, preferring the one farthest from
        the robot it clears the path for (and never onto that robot's
        goal). Busy blockers keep their own tasks; failures are swallowed —
        the next trigger retries."""
        idle = [r for r in blockers if r is not requester and r.idle()]
        if not idle:
            return
        pos = requester.state.agv_position
        here = (pos.x, pos.y) if pos else (0.0, 0.0)

        def dist(node_id: str) -> float:
            n = self.map.node(node_id)
            return (n.x - here[0]) ** 2 + (n.y - here[1]) ** 2

        blocker = min(idle, key=lambda r: dist(r.state.last_node_id))
        busy = self.map.busy_nodes(exclude_serial=blocker.serial)
        if goal:
            busy.add(goal)  # clearing the path must not occupy its endpoint
        busy.discard(blocker.state.last_node_id)  # it stands there: may leave
        cost = self.map.traffic_cost_away(here, busy)
        node = self.map.node(blocker.state.last_node_id)
        options = [(cost(Edge(start=node, end=self.map.node(nid))), nid)
                   for nid in self.map.neighbors()[node.id] if nid not in busy]
        if not options:
            return  # hemmed in: hold
        try:
            self._direct_order(blocker, min(options)[1])
        except PathNotFound:
            pass  # lost the race or no free route: a later trigger retries

    # --- assignment ----------------------------------------------------------------
    def _assign(self) -> None:
        """One dispatch tick: every idle robot takes the first ready task it
        can route (priority desc, FIFO within), so as many tasks activate
        per tick as there are idle robots. A task one robot cannot route is
        skipped for that robot only — blocked work never starves the rest.
        A directed order (task.preferred) is only ever handed to its own
        robot. Caller must hold the lock."""
        ready = sorted(t for t in self.journal.values()
                       if t.status == "queued"
                       and all(r.status == "done" for r in t.ref))
        for robot in sorted(self.map.robots.values(), key=lambda r: r.serial):
            if not robot.idle():
                continue
            nudged = False
            for task in ready:
                if task.status != "queued":
                    continue  # taken by an earlier robot this tick
                if task.preferred and task.preferred != robot.serial:
                    continue  # a directed order waits for its own robot
                start = robot.state.last_node_id or self.map.parking_ids()[0]
                pos = robot.state.agv_position
                heading = pos.theta if pos else 0.0
                try:
                    program = self._compile(task, robot.serial, start, heading,
                                            (pos.x, pos.y) if pos else None)
                except PathNotFound as exc:
                    if not nudged:  # one give-way nudge per robot per tick
                        nudged = True
                        self._clear_nearest_idle_blocker(exc.blockers, robot,
                                                         goal=task.node)
                    continue  # next task: this one waits for clearer traffic
                self._activate(robot, task, program)
                break  # this robot is busy now: one task per robot per tick

    # --- snapshots -------------------------------------------------------------------
    def snapshot(self) -> dict:
        with self._lock:
            robots = []
            for serial in self.serials():
                r = self.map.robots[serial]
                pos = r.state.agv_position
                route, action_nodes = r.remaining_route()
                robots.append({
                    "serial": serial,
                    "status": r.status,
                    "x": pos.x if pos else None,
                    "y": pos.y if pos else None,
                    "theta": pos.theta if pos else None,
                    "lastNodeId": r.state.last_node_id,
                    "programId": r.state.program_id or "-",
                    "goal": route[-1] if route else r.state.last_node_id,
                    "errors": [e.error_type for e in r.state.errors] or ["-"],
                    "route": route,
                    "actionNodes": action_nodes,
                    "stuck": r.stuck,
                    "unstable": r.unstable,
                    "saying": r.state.saying,
                    "msgs": r.msgs,
                })
            return {
                "queuedTasks": len(self.queued()),
                "activeTask": self._active_task_id,
                "robots": robots,
                "tapes": self.tapes.snapshot() if self.tapes else None,
            }
