"""Dispatcher: part of the web server, a memoized singleton managing all
robots and the prioritized task queue. Robots live elsewhere (ROS2 pods)
and report over MQTT; this class only sends programs and tracks the last
State each robot reported (the fleet itself lives on the map: map.robots).

Assignment is event-driven: a new task or an incoming idle State hands
queued work to any connected idle robot (priority desc, FIFO within a
priority; cancelled entries are skipped lazily). Tasks may depend on older
tasks (`ref`): they route only once every dependency is done, inherit
failed/cancelled from them, and re-enqueue (instead of failing) while
traffic blocks their only route. Every task ever submitted lives in the
journal; the queue only orders what is still routable.

No persistent state: everything lives in RAM. Only robots registered via
the API are tracked — State messages from unknown serials are ignored, so
no ghosts survive a server restart.
"""
import itertools
import math
import os
import queue
import random
import threading

from lib.models import ACTIONS, MapGraph, PathNotFound, Task
from lib.rpc import Part, Program, State
from lib.singleton import PyMemoizedSafe
from lib.world import angle_diff
from server.robot import Robot
from server.transport import connect_broker


class Dispatcher(metaclass=PyMemoizedSafe):
    def __init__(self, name: str = "default", *, map_graph: MapGraph = None) -> None:
        self.name = name
        self.map = map_graph
        self._client = connect_broker(os.environ.get("MQTT_HOST", "mosquitto"))
        self.journal: dict[str, Task] = {}  # every task ever submitted (id -> Task)
        self._queue: queue.PriorityQueue = queue.PriorityQueue()
        self._seq = itertools.count()  # submission order, for FIFO within a priority
        self._active_task_id: str | None = None
        self.auto_events = False
        self._rng = random.Random()
        self._lock = threading.RLock()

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
            if robot.task_id == self._active_task_id:
                self._cancel_active_task()
            robot.publish_program(Program(program_id="", serial_number=serial))
            robot.close()
            del self.map.robots[serial]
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
                robot.task_id = None
                robot.program = None
                if task is not None and self._active_task_id == task.id:
                    self._active_task_id = None
            if not state.program_id:  # robot is idle: maybe hand it work
                if (self.auto_events and not self.queued()
                        and self._active_task_id is None):
                    self.spawn_random_event()  # -> submit_task -> _assign
                self._assign()

    # --- tasks ------------------------------------------------------------------
    def submit_task(self, node: str, priority: int = 0,
                    action: str | None = None, duration: float = 2.0,
                    ref: list[str] | None = None) -> Task:
        """New task -> journal + queue. `ref` are predecessor task ids; each
        must already be in the journal (which makes dependency cycles
        impossible: deps always point at older tasks)."""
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
            self._queue.put(task)
            self._assign()
        return task

    def spawn_random_event(self) -> Task:
        return self.submit_task(
            self._rng.choice(self.map.nodes).id,
            priority=self._rng.randint(0, 3),
            action="wait",
            duration=round(self._rng.uniform(1.0, 3.0), 1),
        )

    def _next_task(self, skip: set[str] | None = None) -> Task | None:
        """Pop the highest-priority routable task: all refs done, not in
        `skip`. Lazily-removed entries drop; dep-pending and skipped ones
        are re-queued (an unready high-priority task never blocks a ready
        lower one)."""
        skip, parked = skip or set(), []
        while True:
            try:
                task = self._queue.get_nowait()
            except queue.Empty:
                for t in parked:
                    self._queue.put(t)
                return None
            if task.status != "queued":
                continue  # cancelled entry: lazy delete
            if task.id not in skip and all(t.status == "done" for t in task.ref):
                for t in parked:
                    self._queue.put(t)
                return task
            parked.append(task)

    def queued(self) -> list[Task]:
        with self._lock:
            return sorted(t for t in self.journal.values() if t.status == "queued")

    def remove_queued(self, task_id: str) -> bool:
        with self._lock:
            task = self.journal.get(task_id)
            if task is not None and task.status == "queued":
                task.status = "cancelled"  # lazy delete from the PriorityQueue
                self._propagate(task, "cancelled")
                return True
            return False

    def cancel_robot(self, serial: str) -> bool:
        with self._lock:
            robot = self.map.robots.get(serial)
            if robot is None or not robot.state.program_id:
                return False
            robot.publish_program(Program(program_id="", serial_number=serial))
            task = self.journal.get(robot.task_id or "")
            robot.task_id = None
            robot.program = None
            if task is not None and self._active_task_id == task.id:
                self._cancel_active_task()
            return True

    def _cancel_active_task(self) -> None:
        task = self.journal.get(self._active_task_id or "")
        if task is not None and task.status == "active":
            task.status = "cancelled"
            self._propagate(task, "cancelled")
        self._active_task_id = None

    def _propagate(self, task: Task, status: str) -> None:
        """State inheritance: a failed/cancelled task settles its dependents
        (transitively). Only queued tasks inherit."""
        stack = [task]
        while stack:
            settled = stack.pop()
            for other in self.journal.values():
                if other.status == "queued" and any(d.id == settled.id for d in other.ref):
                    other.status = status
                    stack.append(other)

    def task_history(self) -> list[Task]:
        with self._lock:
            return sorted(self.journal.values(), key=lambda t: t.created_at)

    # --- compilation ---------------------------------------------------------------
    def _compile(self, task: Task, serial: str, start_node: str, heading: float) -> Program:
        """Route -> flat RPC parts: rotate + move per hop, dwell at the goal.
        shortcut: assumes unit axis-aligned edges (true for all shipped maps)."""
        parts: list[Part] = []
        heading %= 2 * math.pi
        prev = start_node
        for node_id in self.map.shortest_path(start_node, task.node)[1:]:
            nxt = self.map.node(node_id)
            bearing = math.atan2(nxt.y - self.map.node(prev).y, nxt.x - self.map.node(prev).x)
            deg = math.degrees(angle_diff(bearing, heading))
            if abs(deg) > 0.5:
                parts.append(Part(op="rotate", deg=round(deg)))
            parts.append(Part(op="move", meters=1.0, node=node_id))
            heading = bearing
            prev = node_id
        if task.action in ACTIONS:
            parts.append(Part(op=task.action, seconds=task.duration))
        return Program(program_id=task.id, priority=task.priority,
                       serial_number=serial, parts=parts)

    # --- assignment ----------------------------------------------------------------
    def _assign(self) -> None:
        """Hand queued tasks to idle robots; caller must hold the lock."""
        assigned: set[str] = set()
        parked: set[str] = set()  # unroutable this round (traffic): re-queued, skipped
        while True:
            task = self._next_task(skip=parked)
            if task is None:
                return
            robot = next((r for r in sorted(self.map.robots.values(),
                                            key=lambda x: x.serial)
                          if r.idle() and r.serial not in assigned), None)
            if robot is None:
                self._queue.put(task)  # nobody idle: back in the queue
                return
            start = robot.state.last_node_id or self.map.parking_ids()[0]
            heading = robot.state.agv_position.theta if robot.state.agv_position else 0.0
            try:
                program = self._compile(task, robot.serial, start, heading)
            except PathNotFound:
                self._queue.put(task)  # busy traffic: retry on a later trigger
                parked.add(task.id)
                continue
            task.status = "active"
            task.assigned_to = robot.serial
            robot.program = program
            robot.task_id = task.id
            self._active_task_id = task.id
            robot.publish_program(program)
            assigned.add(robot.serial)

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
                })
            return {
                "autoEvents": self.auto_events,
                "queuedTasks": len(self.queued()),
                "activeTask": self._active_task_id,
                "robots": robots,
            }
