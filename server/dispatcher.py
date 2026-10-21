"""Dispatcher: part of the web server, a memoized singleton managing all
robots and the prioritized task queue. Robots live elsewhere (ROS2 pods)
and report over MQTT; this class only sends programs and tracks the last
State each robot reported (the fleet itself lives on the map: map.robots).

Assignment is event-driven: a new task or an incoming idle State hands
queued work to any connected idle robot (priority desc, FIFO within a
priority; cancelled entries are skipped lazily).

No persistent state: everything lives in RAM. Only robots registered via
the API are tracked — State messages from unknown serials are ignored, so
no ghosts survive a server restart.
"""
from __future__ import annotations

import itertools
import math
import os
import queue
import random
import threading

from pysingleton import PyMemoized

from lib.models import ACTIONS, MapGraph, PathNotFound, Task
from lib.rpc import Part, Program, State
from lib.world import angle_diff
from server.robot import Robot
from server.transport import connect_broker


class Dispatcher(metaclass=PyMemoized):
    def __init__(self, name: str = "default", *, map_graph: MapGraph = None) -> None:
        self.name = name
        self.map = map_graph
        self._client = connect_broker(os.environ.get("MQTT_HOST", "mosquitto"))
        self._tasks: dict[str, Task] = {}  # every task ever submitted (id -> Task)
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
                task = self._tasks.get(robot.task_id or "")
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
                    action: str | None = None, duration: float = 2.0) -> Task:
        task = Task(node=node, priority=priority, seq=next(self._seq),
                    action=action, duration=duration)
        with self._lock:
            self._tasks[task.id] = task
            self._queue.put(task)
            self._assign()
        return task

    def spawn_random_event(self) -> Task:
        goal = self._rng.choice(self.map.nodes)
        action = self._rng.choice([None, *ACTIONS])
        duration = round(self._rng.uniform(1.0, 3.0), 1)
        return self.submit_task(goal.id, priority=self._rng.randint(0, 3),
                                action=action, duration=duration)

    def _next_task(self) -> Task | None:
        """Pop the highest-priority queued task, skipping lazily-removed ones."""
        while True:
            try:
                task = self._queue.get_nowait()
            except queue.Empty:
                return None
            if task.status == "queued":
                return task

    def queued(self) -> list[Task]:
        with self._lock:
            return sorted(t for t in self._tasks.values() if t.status == "queued")

    def remove_queued(self, task_id: str) -> bool:
        with self._lock:
            task = self._tasks.get(task_id)
            if task is not None and task.status == "queued":
                task.status = "cancelled"  # lazy delete from the PriorityQueue
                return True
            return False

    def cancel_robot(self, serial: str) -> bool:
        with self._lock:
            robot = self.map.robots.get(serial)
            if robot is None or not robot.state.program_id:
                return False
            robot.publish_program(Program(program_id="", serial_number=serial))
            task = self._tasks.get(robot.task_id or "")
            robot.task_id = None
            robot.program = None
            if task is not None and self._active_task_id == task.id:
                self._cancel_active_task()
            return True

    def _cancel_active_task(self) -> None:
        task = self._tasks.get(self._active_task_id or "")
        if task is not None and task.status == "active":
            task.status = "cancelled"
        self._active_task_id = None

    def task_history(self) -> list[Task]:
        with self._lock:
            return sorted(self._tasks.values(), key=lambda t: t.created_at)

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
        while True:
            task = self._next_task()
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
                task.status = "failed"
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
