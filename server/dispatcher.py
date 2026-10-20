"""Dispatcher: part of the web server, a memoized singleton managing all
robots and the prioritized task queue.

Assignment algorithm (v0.1): strictly serial — one active order in the whole
fleet. The queue is a queue.PriorityQueue of comparable Tasks (priority
desc, FIFO within a priority); cancelled entries are skipped lazily. The
fleet view is built exclusively from incoming VDA5050 State messages, so
local (MemoryTransport) and deployed (MQTT) robots are handled by exactly
the same code path.

Singleton: metaclass=PyMemoized keys instances on the first ctor arg (`name`,
the map name) — same name returns the same instance; weak references let
unreferenced instances (e.g. one per test) be collected.
"""
from __future__ import annotations

import itertools
import queue
import random
import threading
import time

from pysingleton import PyMemoized

from lib.agent import RobotAgent
from lib.graph import Graph, PathNotFound
from lib.models import ACTIONS, DROP, PICK, WAIT, MapGraph, Task, TaskStep
from lib.vda5050 import Action, ActionParameter, NodePosition, Order, OrderEdge, OrderNode, State
from lib.world import Body, PhysicalWorld
from server.transport import Transport

CONNECTED_TIMEOUT = 2.0  # s without a state -> robot counts as offline


class RobotRecord:
    def __init__(self, serial: str) -> None:
        self.serial = serial
        self.state = State(serial_number=serial)
        self.updated = 0.0
        self.order: Order | None = None
        self.task_id: str | None = None

    def apply(self, state: State) -> None:
        self.state = state
        self.updated = time.monotonic()

    def connected(self) -> bool:
        return (time.monotonic() - self.updated) < CONNECTED_TIMEOUT

    def idle(self) -> bool:
        return self.connected() and not self.state.order_id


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
    def spawn_local_robot(self, serial: str, node_id: str) -> None:
        with self._lock:
            if serial in self._records:
                raise ValueError(f"robot {serial!r} already exists")
            node = self.map.node(node_id)
            body = self.world.add_body(Body(node.x, node.y))
            agent = RobotAgent(serial, body, lambda st: self.transport.publish_state(serial, st))
            agent.set_last_known_node(node_id)
            self._agents[serial] = agent
            record = RobotRecord(serial)
            record.apply(agent.build_state())
            self._records[serial] = record
            self.transport.register_robot(serial, agent.receive_order)  # type: ignore[arg-type]

    def serials(self) -> list[str]:
        return sorted(self._records)

    def _on_state(self, serial: str, state: State) -> None:
        with self._lock:
            record = self._records.get(serial)
            if record is None:
                record = self._records[serial] = RobotRecord(serial)  # MQTT robots self-register
            prev_order = record.state.order_id
            record.apply(state)
            if prev_order and not state.order_id:  # order finished or cancelled
                task = self._tasks.get(record.task_id or "")
                if task is not None and task.status == "active":
                    task.status = "done"
                record.task_id = None
                record.order = None
                if task is not None and self._active_task_id == task.id:
                    self._active_task_id = None

    # --- tasks ------------------------------------------------------------------
    def submit_task(self, steps: list[TaskStep], priority: int = 0) -> Task:
        task = Task(steps=steps, priority=priority, seq=next(self._seq))
        with self._lock:
            self._tasks[task.id] = task
            self._queue.put(task)
        return task

    def spawn_random_event(self) -> Task:
        goal = self._rng.choice(self.map.nodes)
        action = self._rng.choice([None, WAIT, PICK, DROP, None])  # 40% with an action
        duration = round(self._rng.uniform(1.0, 3.0), 1)
        return self.submit_task([TaskStep(node=goal.id, action=action, duration=duration)],
                                priority=self._rng.randint(0, 3))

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
            if record is None or not record.state.order_id:
                return False
            self.transport.publish_order(serial, Order(order_id="", serial_number=serial))
            task = self._tasks.get(record.task_id or "")
            if task is not None and task.status == "active":
                task.status = "cancelled"
            record.task_id = None
            record.order = None
            if task is not None and self._active_task_id == task.id:
                self._active_task_id = None
            return True

    def task_history(self) -> list[Task]:
        with self._lock:
            return sorted(self._tasks.values(), key=lambda t: t.created_at)

    # --- planning -----------------------------------------------------------------
    def _plan(self, task: Task, serial: str, start_node: str) -> Order:
        route = [start_node]
        step_ends: list[int] = []  # route index of each step's target node
        prev = start_node
        for step in task.steps:
            route += self.graph.shortest_path(prev, step.node)[1:]
            step_ends.append(len(route) - 1)
            prev = step.node
        nodes = [
            OrderNode(
                node_id=nid,
                sequence_id=i,
                node_position=self.map.node(nid).position,
            ) for i, nid in enumerate(route)
        ]
        for step, end in zip(task.steps, step_ends):
            if step.action in ACTIONS:
                nodes[end].actions.append(Action(
                    action_id=f"{task.id}-{end}",
                    action_type=step.action,
                    blocking_type="HARD" if step.action == WAIT else "SOFT",
                    action_parameters=(
                        [ActionParameter(key="duration", value=step.duration)]
                        if step.action == WAIT else []),
                ))
        edges = [
            OrderEdge(edge_id=f"{route[i]}-{route[i+1]}", sequence_id=i,
                      start_node_id=route[i], end_node_id=route[i + 1])
            for i in range(len(route) - 1)
        ]
        return Order(order_id=task.id, priority=task.priority,
                     serial_number=serial, nodes=nodes, edges=edges)

    # --- main loop -----------------------------------------------------------------
    def tick(self, dt: float) -> None:
        with self._lock:
            if self.auto_events and not self.queued() and self._active_task_id is None:
                self.spawn_random_event()
            self.world.step(dt)
            for agent in self._agents.values():
                agent.tick(dt)
            if self._active_task_id is None:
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
            try:
                order = self._plan(task, robot.serial, start)
            except PathNotFound:
                task.status = "failed"
                continue
            task.status = "active"
            task.assigned_to = robot.serial
            robot.order = order
            robot.task_id = task.id
            self._active_task_id = task.id
            self.transport.publish_order(robot.serial, order)
            return

    # --- snapshots -------------------------------------------------------------------
    def robot_status(self, record: RobotRecord) -> str:
        if not record.connected():
            return "offline"
        st = record.state
        if st.errors:
            return "error"
        if any(a.action_status == "RUNNING" for a in st.action_states):
            return "waiting"
        if st.order_id:
            return "moving"
        return "idle"

    @staticmethod
    def _remaining_route(record: RobotRecord) -> tuple[list[str], list[str]]:
        """Orange highlight = not-yet-driven path only, from the robot's
        reported lastNodeId through nodeStates; the driven tail is dropped."""
        st = record.state
        if not record.order or not st.order_id:
            return [], []
        route = [n.node_id for n in st.node_states]
        head = st.last_node_id
        if head and (not route or route[0] != head):
            route = [head] + route  # line starts under the robot
        action_nodes = [n.node_id for n in st.node_states if n.actions]
        if head and any(a.action_status == "RUNNING" for a in st.action_states):
            action_nodes.append(head)  # current node stays orange while its action runs
        return route, action_nodes

    def snapshot(self) -> dict:
        with self._lock:
            robots = []
            for serial in self.serials():
                r = self._records[serial]
                pos = r.state.agv_position
                route, action_nodes = self._remaining_route(r) if r.order else ([], [])
                if r.order and not route:  # acceptance state not yet arrived
                    route, action_nodes = r.order.route(), r.order.action_nodes()
                robots.append({
                    "serial": serial,
                    "status": self.robot_status(r),
                    "x": pos.x if pos else None,
                    "y": pos.y if pos else None,
                    "theta": pos.theta if pos else None,
                    "lastNodeId": r.state.last_node_id,
                    "orderId": r.state.order_id or "-",
                    "goal": r.order.route()[-1] if r.order else "-",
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

