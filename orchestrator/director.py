"""Mission director: turns console/event ops into robot missions.

Movement goes through the orchestrator route follower (sliding claim
windows, junction passing) - missions only care about phase nodes:

- fetch:  shelf -> (0.5-1 s take) -> recorder -> (wait empty) -> (0.5-1 s mount)
- return: recorder -> (0.5-1 s unmount) -> shelf -> (0.5-1 s drop)
- deliver: random node -> (0.5-1 s)                    [queue mode only]

Robot selection: closest idle robot by BFS hop distance (bruteforce).
Recorder selection: oldest-used free recorder, skipping recorders that
already have a fetch in flight (no queue-driven swap thrash).
"""
from __future__ import annotations

import random
import time

from orchestrator.storage import Storage, StorageError, norm_path, tokenize

HELP_LINES = [
    "commands:",
    "  help                - this text",
    "  list                - all files: path, size, tape, position",
    "  read <path>         - print file content",
    '  write "<text>" <path> - write text (quotes join spaces/newlines)',
    "  remove <path>       - delete file, empty dirs vanish",
]
HANDLING = (0.5, 1.0)


class Mission:
    _seq = 0

    def __init__(self, kind: str, tape_id: str = "", recorder: str = "", shelf: str = ""):
        Mission._seq += 1
        self.id = Mission._seq
        self.kind = kind
        self.tape_id = tape_id
        self.recorder = recorder
        self.shelf = shelf
        self.robot: str | None = None
        self.phase = 0
        self.handling_until: float | None = None
        self.done = False

    def phases(self) -> int:
        return 2 if self.kind in ("fetch", "return") else 1

    def target(self, storage: Storage) -> str | None:
        if self.kind == "fetch":
            if self.phase == 0:
                for node, tapes in storage.shelves.items():
                    if self.tape_id in tapes:
                        return node
                return None
            return self.recorder
        if self.kind == "return":
            return self.recorder if self.phase == 0 else self.shelf
        return self.shelf  # deliver

    def carrying(self) -> bool:
        return self.kind == "fetch" and self.phase == 1 or \
               self.kind == "return" and self.phase == 1


class Task:
    _seq = 0

    def __init__(self, term: str, op: str, path: str, text: str,
                 tape_id: str, missions: list[Mission]):
        Task._seq += 1
        self.id = Task._seq
        self.term = term
        self.op = op
        self.path = path
        self.text = text
        self.tape_id = tape_id
        self.missions = missions

    @property
    def done(self) -> bool:
        return all(m.done for m in self.missions)

    def describe(self) -> str:
        if not self.missions:
            return self.op
        parts = []
        for m in self.missions:
            if m.kind == "fetch":
                parts.append(f"fetch {m.tape_id}->{m.recorder}")
            elif m.kind == "return":
                parts.append(f"return {m.tape_id}")
            else:
                parts.append("deliver")
        return f"{self.op}: " + ", ".join(parts)


class Director:
    def __init__(self, storage: Storage, graph, console_cb):
        self.storage = storage
        self.graph = graph
        self.console = console_cb          # (term, lines, state)
        self.start_route = None            # set by orchestrator
        self.tasks: list[Task] = []
        self.missions: list[Mission] = []

    # --- command entry ------------------------------------------------------
    def submit(self, term: str, line: str) -> None:
        try:
            tokens = tokenize(line)
        except StorageError as e:
            self.console(term, [str(e)])
            return
        if not tokens:
            return
        cmd = tokens[0]
        try:
            if cmd == "help" and len(tokens) == 1:
                self.console(term, HELP_LINES)
            elif cmd == "list" and len(tokens) == 1:
                rows = self.storage.catalog()
                if not rows:
                    self.console(term, ["no files"])
                else:
                    self.console(term, [f"{r['path']:38} {r['size']:>6}  "
                                        f"{r['tape']:8} {r['pos']}" for r in rows])
            elif cmd == "read" and len(tokens) == 2:
                self._submit_op(term, "read", norm_path(tokens[1]), "")
            elif cmd == "write" and len(tokens) == 3:
                self._submit_op(term, "write", norm_path(tokens[2]), tokens[1])
            elif cmd == "remove" and len(tokens) == 2:
                self._submit_op(term, "remove", norm_path(tokens[1]), "")
            else:
                self.console(term, ["bad command, try help"])
        except StorageError as e:
            self.console(term, [str(e)])

    def busy_recorders(self) -> set[str]:
        return {m.recorder for m in self.missions
                if m.kind == "fetch" and not m.done}

    def _submit_op(self, term: str, op: str, path: str, text: str) -> None:
        plan = self.storage.plan(op, path, text, self.busy_recorders())
        missions = [Mission(m["kind"], tape_id=m["tape"], recorder=plan["recorder"])
                    for m in plan["missions"]]
        if self.storage.storage_mode:
            for m in missions:
                if m.kind == "fetch":
                    for node, tapes in self.storage.shelves.items():
                        if m.tape_id in tapes:
                            m.shelf = node
                elif m.kind == "return":
                    m.shelf = self.storage.shelf_with_slot(
                        self.storage.tapes[m.tape_id].home)
        else:
            targets = [n for n, d in self.graph.nodes.items() if d["type"] == "path"]
            missions = [Mission("deliver", shelf=random.choice(targets) if targets else "")]
        if missions:
            for m in missions:
                self.missions.append(m)
            task = Task(term, op, path, text, plan["tape"], missions)
            self.tasks.append(task)
            state = "waiting for robot"
            if any(m.kind in ("fetch", "return") for m in missions):
                state = "sleeping: fetching tape"
            self.console(term, [f"[{state}: {task.describe()}]"])
        else:
            # tape already mounted (or queue-mode fast path): execute now, once
            self._apply(Task(term, op, path, text, plan["tape"], []))

    # --- runtime -------------------------------------------------------------
    def tick(self, fleet, start_route, now: float) -> None:
        self.start_route = start_route
        for task in [t for t in self.tasks if not t.done]:
            for m in task.missions:
                self._tick_mission(m, fleet, now)
            if task.done:
                self._apply(task)
        self.tasks = [t for t in self.tasks if not t.done]
        self.missions = [m for m in self.missions if not m.done or
                         any(m in t.missions for t in self.tasks)]

    def _tick_mission(self, m: Mission, fleet, now: float) -> None:
        if m.done:
            return
        if m.robot is None:
            self._assign(m, fleet, now)
            return
        r = fleet.robots.get(m.robot)
        if r is None or not r.online or r.stuck():
            return  # lost routes handled via on_route_lost; wait for reassignment
        if r.route and (r.route_purpose != "mission" or
                        r.route_meta.get("mission") != m.id):
            return  # robot is moving for someone else
        target = m.target(self.storage)
        node = r.state.get("lastNodeId", "")
        if node != target:
            if not r.route and not r.busy():
                self._go(m, fleet)  # idle off-route (window gap): re-issue
            return
        # at the phase node: mount-wait for swaps
        if m.kind == "fetch" and m.phase == 1 and \
                self.storage.recorders.get(m.recorder) is not None:
            return
        if m.handling_until is None:
            m.handling_until = now + random.uniform(*HANDLING)
            return
        if now < m.handling_until:
            return
        m.handling_until = None
        try:
            self._transition(m, fleet)
        except StorageError as e:
            self._fail(m, fleet, str(e))

    def _assign(self, m: Mission, fleet, now: float) -> None:
        target = m.target(self.storage)
        if target is None:
            m.done = True
            return
        best, best_d = None, None
        for r in fleet.robots.values():
            if not r.online or r.stuck() or r.busy() or r.mission or r.route:
                continue
            if r.state.get("operatingMode") != "AUTOMATIC":
                continue
            start = r.state.get("lastNodeId", "")
            if start not in self.graph.nodes:
                continue
            d = self.graph.distances(start).get(target)
            if d is not None and (best_d is None or d < best_d):
                best, best_d = r, d
        if best is None:
            return
        m.robot = best.serial
        m.assigned_at = now
        best.mission = m.id
        best.parked = False
        node = best.state.get("lastNodeId", "")
        if node == target:
            m.handling_until = now + random.uniform(*HANDLING)  # already there
        elif not self.start_route(best.serial, target, "mission", {"mission": m.id}):
            m.robot = None
            best.mission = None

    # --- route follower callbacks --------------------------------------------
    def on_arrive(self, r, meta: dict) -> None:
        """Route completed: start the phase handling timer (tick does the rest)."""
        mid = meta.get("mission")
        for m in self.missions:
            if m.id == mid and m.robot == r.serial:
                m.handling_until = time.time() + random.uniform(*HANDLING)
                return

    def on_route_lost(self, r) -> None:
        """Robot went manual/stuck/offline/dropped: unassign its mission.
        A tape in transit is dropped back onto its home shelf (MVP physics)."""
        for m in self.missions:
            if m.robot == r.serial and not m.done:
                if m.carrying():
                    try:
                        if m.kind == "fetch":
                            self.storage.drop_to_shelf(m.tape_id)
                        else:  # return phase 1: tape came off the recorder
                            self.storage.mount(m.recorder, m.tape_id)
                    except StorageError:
                        pass
                m.robot = None
                m.phase = 0
                m.handling_until = None
        if r.mission:
            r.mission = None

    def _transition(self, m: Mission, fleet) -> None:
        if m.kind == "fetch":
            if m.phase == 0:
                self.storage.take_from_shelf(m.tape_id)
                m.phase = 1
                self._go(m, fleet)
            else:
                self.storage.mount(m.recorder, m.tape_id)
                self._finish(m, fleet)
        elif m.kind == "return":
            if m.phase == 0:
                self.storage.unmount(m.recorder)
                m.phase = 1
                self._go(m, fleet)
            else:
                self.storage.drop_to_shelf(m.tape_id)
                self._finish(m, fleet)
        else:  # deliver
            self._finish(m, fleet)

    def _go(self, m: Mission, fleet) -> None:
        target = m.target(self.storage)
        if target is None:
            self._finish(m, fleet)
            return
        r = fleet.robots.get(m.robot) if m.robot else None
        if r is None:
            return
        node = r.state.get("lastNodeId", "")
        if node == target:
            m.handling_until = time.time() + random.uniform(*HANDLING)
        else:
            self.start_route(m.robot, target, "mission", {"mission": m.id})

    def _finish(self, m: Mission, fleet) -> None:
        m.done = True
        if m.robot:
            r = fleet.robots.get(m.robot)
            if r and r.mission == m.id:
                r.mission = None

    def _fail(self, m: Mission, fleet, why: str) -> None:
        m.done = True
        if m.robot:
            r = fleet.robots.get(m.robot)
            if r and r.mission == m.id:
                r.mission = None
        for t in self.tasks:
            if m in t.missions and t.term:
                self.console(t.term, [f"mission error: {why}"])

    # --- task application -----------------------------------------------------
    def _apply(self, task: Task) -> None:
        if task.term:
            try:
                self.console(task.term, self.storage.apply(
                    task.op, task.path, task.text, task.tape_id))
            except StorageError as e:
                self.console(task.term, [str(e)])
        else:
            try:
                self.storage.apply(task.op, task.path, task.text, task.tape_id)
            except StorageError:
                pass

    # --- events (queue mode) ---------------------------------------------------
    def random_op(self) -> tuple[str, str, str]:
        cat = self.storage.catalog()
        if cat and random.random() < 0.5:
            row = random.choice(cat)
            op = "remove" if random.random() < 0.25 else "read"
            return op, row["path"], ""
        words = ["alpha", "beta", "gamma", "delta", "kappa", "omega", "zeta"]
        path = "/ev/" + random.choice(words) + str(random.randint(0, 999))
        text = " ".join(random.choices(words, k=random.randint(4, 20)))
        return "write", path, text

    @property
    def queue_len(self) -> int:
        return sum(1 for t in self.tasks if not t.done)
