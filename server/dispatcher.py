"""Dispatcher: part of the web server, a memoized singleton managing all
robots and the prioritized task queue.

Assignment algorithm (v0.1): strictly serial — one active program in the
whole fleet. The queue is a queue.PriorityQueue of comparable Tasks (priority
desc, FIFO within a priority); cancelled entries are skipped lazily.

No persistent state: everything lives in RAM. Only robots this process
created (startup locals, POST /api/robots) are tracked — State messages from
unknown serials are ignored, so no ghosts survive a server restart.
"""
from __future__ import annotations

import itertools
import math
import queue
import random
import threading
import time

from pysingleton import PyMemoized

from lib.agent import RobotAgent
from lib.graph import Graph, PathNotFound
from lib.models import ACTIONS, MapGraph, Task
from lib.rpc import AgvPosition, Part, Program, State
from lib.world import Body, PhysicalWorld, angle_diff
from server.transport import Transport

CONNECTED_TIMEOUT = 2.0  # s without a state -> robot counts as offline


class RobotRecord:
    def __init__(self, serial: str, node_id: str, x: float, y: float) -> None:
        self.serial = serial
        self.state = State(serial_number=serial, last_node_id=node_id,
                           agv_position=AgvPosition(x=x, y=y, theta=0.0))
        self.updated = 0.0
        self.program: Program | None = None
        self.task_id: str | None = None

    def apply(self, state: State) -> None:
        self.state = state
        self.updated = time.monotonic()

    def connected(self) -> bool:
        return (time.monotonic() - self.updated) < CONNECTED_TIMEOUT

    def idle(self) -> bool:
        return self.connected() and not self.state.program_id


class Dispatcher(metaclass=PyMemoized):
    _PYMEMOIZED_WEAKREF = True

    def __init__(self, name: str, map_graph: MapGraph, transport: Transport) -> None:
        self.name = name
        self.map = map_graph
        self.graph = Graph(map_graph)
        self.transport = transport
        self.world = PhysicalWorld(map_graph.bounds)
        self._agents: dict[str, RobotAgent] = {}
        self._records: dict[str, RobotRecord] = {}
        self._tasks: dict[str, Task] = {}  # every task ever submitted (id -> Task)
        self._queue: queue.PriorityQueue = queue.PriorityQueue()
        self._seq = itertools.count()  # submission order, for FIFO within a priority
        self._active_task_id: str | None = None
        self.auto_events = False
        self._rng = random.Random()
        self._lock = threading.RLock()
        transport.on_state(self._on_state)

    # --- robots ---------------------------------------------------------------
    def register(self, serial: str, node_id: str) -> RobotRecord:
        """Track a robot (e.g. a freshly spawned pod) before its first state."""
        with self._lock:
            if serial in self._records:
                raise ValueError(f"robot {serial!r} already exists")
            node = self.map.node(node_id)
            record = self._records[serial] = RobotRecord(serial, node_id, node.x, node.y)
            return record

    def spawn_local_robot(self, serial: str, node_id: str) -> None:
        with self._lock:
            node = self.map.node(node_id)
            body = self.world.add_body(Body(node.x, node.y))
            agent = RobotAgent(serial, body, self.map,
                               lambda st: self.transport.publish_state(serial, st))
            agent.set_last_known_node(node_id)
            self._agents[serial] = agent
            record = self.register(serial, node_id)
            record.apply(agent.build_state())
            self.transport.register_robot(serial, agent.receive_program)  # type: ignore[arg-type]

    def remove_robot(self, serial: str) -> bool:
        """Forget a robot; local agents/bodies are torn out of the world too."""
        with self._lock:
            record = self._records.get(serial)
            if record is None:
                return False
            if record.task_id == self._active_task_id:
                self._cancel_active_task()
            self.transport.publish_program(serial, Program(program_id="", serial_number=serial))
            self.transport.unregister_robot(serial)
            self._records.pop(serial, None)
            agent = self._agents.pop(serial, None)
            if agent is not None:
                self.world.bodies.remove(agent.body)
            return True

    def serials(self) -> list[str]:
        return sorted(self._records)

    def _on_state(self, serial: str, state: State) -> None:
        with self._lock:
            record = self._records.get(serial)
            if record is None:
                return  # unknown serial (server restarted, pod left over): ignore
            prev_program = record.state.program_id
            record.apply(state)
            if prev_program and not state.program_id:  # program finished or cancelled
                task = self._tasks.get(record.task_id or "")
                if task is not None and task.status == "active":
                    task.status = "done"
                record.task_id = None
                record.program = None
                if task is not None and self._active_task_id == task.id:
                    self._active_task_id = None

    # --- tasks ------------------------------------------------------------------
    def submit_task(self, node: str, priority: int = 0,
                    action: str | None = None, duration: float = 2.0) -> Task:
        task = Task(node=node, priority=priority, seq=next(self._seq),
                    action=action, duration=duration)
        with self._lock:
            self._tasks[task.id] = task
            self._queue.put(task)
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
            record = self._records.get(serial)
            if record is None or not record.state.program_id:
                return False
            self.transport.publish_program(serial, Program(program_id="", serial_number=serial))
            task = self._tasks.get(record.task_id or "")
            record.task_id = None
            record.program = None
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
        for node_id in self.graph.shortest_path(start_node, task.node)[1:]:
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

    # --- main loop -----------------------------------------------------------------
    def tick(self, dt: float) -> None:
        with self._lock:
            if self.auto_events and not self.queued() and self._active_task_id is None:
                self.spawn_random_event()
            self.world.step(dt)
            for agent in self._agents.values():
                agent.tick(dt)
            if not self._queue.empty():
                self._assign()

    def _assign(self) -> None:
        while True:
            task = self._next_task()
            if task is None:
                return
            robot = next((r for r in (self._records[s] for s in self.serials()) if r.idle()), None)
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
            self.transport.publish_program(robot.serial, program)
            return

    # --- snapshots -------------------------------------------------------------------
    def robot_status(self, record: RobotRecord) -> str:
        if not record.connected():
            return "offline"
        st = record.state
        if st.errors:
            return "error"
        if st.waiting:
            return "waiting"
        if st.program_id:
            return "moving"
        return "idle"

    @staticmethod
    def _remaining_route(record: RobotRecord) -> tuple[list[str], list[str]]:
        """Orange highlight = not-yet-driven path only: program move nodes
        after the robot's lastNodeId; the driven tail is dropped."""
        program = record.program
        if program is None or not record.state.program_id:
            return [], []
        route = program.route()
        head = record.state.last_node_id
        try:
            remaining = route[route.index(head) + 1:] if head in route else route
        except ValueError:
            remaining = route
        if head and (not remaining or remaining[0] != head):
            remaining = [head] + remaining  # line starts under the robot
        action_nodes = []
        if program.dwell_part() is not None and remaining:
            action_nodes = [remaining[-1]]  # goal node stays orange until the dwell ends
        return remaining, action_nodes

    def snapshot(self) -> dict:
        with self._lock:
            robots = []
            for serial in self.serials():
                r = self._records[serial]
                pos = r.state.agv_position
                route, action_nodes = self._remaining_route(r)
                robots.append({
                    "serial": serial,
                    "status": self.robot_status(r),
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


def angle_wrap(a: float) -> float:
    """Wrap radians to (-pi, pi]."""
    return (a + math.pi) % (2 * math.pi) - math.pi
