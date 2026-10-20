"""Dispatcher: the process-wide singleton managing all robots and the task queue.

Assignment algorithm (v0.1): strictly serial — one active order in the whole
fleet. The queue is a priority queue (higher priority first, FIFO within a
priority). The fleet view is built exclusively from incoming VDA5050 State
messages, so local (MemoryTransport) and deployed (MQTT) robots are handled
by exactly the same code path.
"""
from __future__ import annotations

import itertools
import random
import threading
import time

from .agent import RobotAgent
from .graph import Graph, PathNotFound
from .models import ACTIONS, DROP, PICK, MapGraph, Task, TaskStep, WAIT
from .transport import Transport
from .vda5050 import Action, ActionParameter, NodePosition, Order, OrderEdge, OrderNode, State
from .world import Body, PhysicalWorld

CONNECTED_TIMEOUT = 2.0  # s without a state -> robot counts as offline


class TaskQueue:
    """Priority queue: highest priority first, FIFO within equal priority.

    Queue sizes are tiny, so `pop` scans for the min entry — no heap to
    desynchronize on reprioritize/remove.
    """

    def __init__(self) -> None:
        self._seq = itertools.count()
        self._entries: dict[str, tuple[int, int, Task]] = {}  # id -> (-priority, seq, task)

    def push(self, task: Task) -> Task:
        self._entries[task.id] = (-task.priority, next(self._seq), task)
        return task

    def pop(self) -> Task | None:
        if not self._entries:
            return None
        entry = min(self._entries.values())
        del self._entries[entry[2].id]
        return entry[2]

    def remove(self, task_id: str) -> bool:
        entry = self._entries.pop(task_id, None)
        if entry is None:
            return False
        entry[2].status = "cancelled"
        return True

    def reprioritize(self, task_id: str, priority: int) -> Task | None:
        entry = self._entries.get(task_id)
        if entry is None:
            return None
        _, seq, task = entry
        task.priority = priority
        self._entries[task_id] = (-priority, seq, task)
        return task

    def peek_order(self) -> list[Task]:
        return [e[2] for e in sorted(self._entries.values())]

    def __len__(self) -> int:
        return len(self._entries)

    def get(self, task_id: str) -> Task | None:
        entry = self._entries.get(task_id)
        return entry[2] if entry else None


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


class Dispatcher:
    def __init__(self, map_graph: MapGraph, transport: Transport) -> None:
        self.map = map_graph
        self.graph = Graph(map_graph)
        self.transport = transport
        self.world = PhysicalWorld(map_graph.bounds)
        self._agents: dict[str, RobotAgent] = {}
        self._records: dict[str, RobotRecord] = {}
        self._tasks: dict[str, Task] = {}
        self._queue = TaskQueue()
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
                if self._active_task_id == (task.id if task else None):
                    self._active_task_id = None

    # --- tasks ------------------------------------------------------------------
    def submit_task(self, steps: list[TaskStep], priority: int = 0) -> Task:
        task = Task(steps=steps, priority=priority)
        with self._lock:
            self._tasks[task.id] = task
            self._queue.push(task)
        return task

    def spawn_random_event(self) -> Task:
        goal = self._rng.choice(self.map.nodes)
        action = self._rng.choice([None, WAIT, PICK, DROP, None])  # 40% with an action
        duration = round(self._rng.uniform(1.0, 3.0), 1)
        return self.submit_task([TaskStep(node=goal.id, action=action, duration=duration)],
                                priority=self._rng.randint(0, 3))

    def queue(self) -> list[Task]:
        with self._lock:
            return self._queue.peek_order()

    def reprioritize(self, task_id: str, priority: int) -> Task | None:
        with self._lock:
            return self._queue.reprioritize(task_id, priority)

    def remove_queued(self, task_id: str) -> bool:
        with self._lock:
            return self._queue.remove(task_id)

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

    def cancel_active(self) -> Task | None:
        with self._lock:
            for record in self._records.values():
                if record.task_id == self._active_task_id:
                    self.cancel_robot(record.serial)
                    break
            return self._tasks.get(self._active_task_id or "")

    def task_history(self) -> list[Task]:
        with self._lock:
            return sorted(self._tasks.values(), key=lambda t: t.created_at)

    # --- planning -----------------------------------------------------------------
    def _plan(self, task: Task, serial: str, start_node: str) -> Order:
        route: list[str] = []
        actions_by_node: dict[str, list[Action]] = {}
        prev = start_node
        for i, step in enumerate(task.steps):
            if step.action and step.action in ACTIONS:
                actions_by_node.setdefault(step.node, []).append(Action(
                    action_id=f"{task.id}-{i}",
                    action_type=step.action,
                    blocking_type="HARD" if step.action == WAIT else "SOFT",
                    action_parameters=(
                        [ActionParameter(key="duration", value=step.duration)]
                        if step.action == WAIT else []),
                ))
            if step.node == prev and route:
                continue  # action on the node we are already at
            path = self.graph.shortest_path(prev, step.node)
            for node_id in path[1:] if route else path:
                if not route or node_id != route[-1]:
                    route.append(node_id)
            prev = step.node
        if not route:
            route = [start_node]
        nodes = [
            OrderNode(
                node_id=nid,
                sequence_id=i,
                node_position=NodePosition(x=self.map.node(nid).x, y=self.map.node(nid).y),
                actions=actions_by_node.get(nid, []),
            ) for i, nid in enumerate(route)
        ]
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
            if self.auto_events and not self._queue and self._active_task_id is None:
                self.spawn_random_event()
            self.world.step(dt)
            for agent in self._agents.values():
                agent.tick(dt)
            if self._active_task_id is None:
                self._assign()

    def _assign(self) -> None:
        while self._queue:
            task = self._queue.pop()
            if task is None:
                break
            robot = next((r for r in (self._records[s] for s in self.serials()) if r.idle()), None)
            if robot is None:
                self._queue.push(task)
                break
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
            break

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
                "queuedTasks": len(self._queue),
                "activeTask": self._active_task_id,
                "robots": robots,
            }


# --- singleton -----------------------------------------------------------------
_DISPATCHER: Dispatcher | None = None


def init_dispatcher(map_graph: MapGraph, transport: Transport) -> Dispatcher:
    """Create the process-wide dispatcher (call once, from app startup)."""
    global _DISPATCHER
    _DISPATCHER = Dispatcher(map_graph, transport)
    return _DISPATCHER


def get_dispatcher() -> Dispatcher:
    if _DISPATCHER is None:
        raise RuntimeError("dispatcher not initialized")
    return _DISPATCHER
