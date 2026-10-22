"""Tape inventory for recorder+shelf maps (the `archive` layout): a virtual
filesystem spread over magnetic tapes, one tape per recorder slot, five
tapes per shelf node (slot 0 = the middle of the shelf's concentric
circles). The store is created by the Dispatcher only when the map has at
least one `recorder` and one `shelf` node; it owns no threads — mission
state advances from task-done callbacks fired by the dispatcher.

Fetching a tape into a recorder is a choreography of ordinary dispatcher
tasks (grab/drop dwells chained with `ref` dependencies), all submitted at
once so any idle robots can run the halves in parallel:

    swap:   A grab@recorder  ->  B drop@shelf slot (refs A)
    fetch:  C grab@shelf     ->  D drop@recorder  (refs C, and A when a
            swap had to empty the recorder first)

The moment A completes the recorder is logically free: D's chain may run on
another robot while B (carrying the old tape away) is still queued. All
bookkeeping happens under the dispatcher's lock (RLock — callbacks arrive
from its threads, requests from API threads).
"""
import random
import time
from pathlib import Path

from lib.models import MapGraph

FILES_PER_TAPE = 5
FILE_MAX_CHARS = 16384  # utf-8 symbols, not bytes
PATH_MAX_CHARS = 128  # with slashes; metadata, never counts into FILE_MAX
TAPE_PRIORITY = 2  # above random events (0-3): the console should feel alive
SLOTS_PER_SHELF = 5  # slot 0 = the middle circle
_SKIP_DIRS = {".git", ".venv", ".pytest_cache", ".roo", "node_modules",
              "__pycache__"}


class Tape:
    """One magnetic tape and its location. `loc` is one of
    ("shelf", node, slot) / ("recorder", node) / ("transit", node) — the
    last meaning: grabbed by a robot and destined for `node`."""

    def __init__(self, tid: str) -> None:
        self.id = tid
        self.loc: tuple = ("shelf", "", 0)
        self.files: dict[str, str] = {}

    @property
    def node(self) -> str:
        return self.loc[1]

    def at_shelf(self, node: str, slot: int) -> None:
        self.loc = ("shelf", node, slot)

    def at_recorder(self, node: str) -> None:
        self.loc = ("recorder", node)

    def in_transit(self, node: str) -> None:
        self.loc = ("transit", node)


class Mission:
    """One `request_tape` choreography: the tape wanted, the recorder it is
    headed to and (when that recorder was loaded) the displaced tape with
    the shelf slot reserved for it."""

    def __init__(self, tape: Tape, recorder: str) -> None:
        self.tape = tape
        self.recorder = recorder
        self.displaced: Tape | None = None
        self.slot: tuple[str, int] | None = None  # reserved (node, slot)
        self.tasks: dict[str, str] = {}  # task id -> role
        self.done = False
        self.on_event = None  # callable(message): progress lines
        self.on_done = None
        self.on_error = None


class TapeStore:
    """Tapes, the recorder last-use clock and the task choreography around
    them. Lives on the dispatcher (`dispatcher.tapes`), dies with it on a
    map switch — like everything here, RAM only."""

    def __init__(self, dispatcher, rng: random.Random | None = None) -> None:
        self.d = dispatcher
        self._lock = dispatcher._lock
        self._rng = rng or random.Random()
        self.tapes: dict[str, Tape] = {}
        shelves = [n.id for n in sorted(self.map.nodes, key=lambda n: n.id)
                   if n.type == "shelf"]
        self.shelves = shelves
        self.recorders = [n.id for n in sorted(self.map.nodes,
                                               key=lambda n: n.id)
                          if n.type == "recorder"]
        num = 0
        for node in shelves:
            for slot in range(SLOTS_PER_SHELF):
                num += 1
                tape = Tape(f"T{num:02d}")
                tape.at_shelf(node, slot)
                self.tapes[tape.id] = tape
        self.recorder_used: dict[str, float] = {r: 0.0
                                                for r in self.recorders}
        self._claims: set[str] = set()  # recorders targeted by a mission
        self._slot_res: dict[tuple[str, int], str] = {}  # (node, slot) -> tape
        self._by_task: dict[str, Mission] = {}
        self._prefill()
        dispatcher.on_task_done.append(self.on_task_done)

    @property
    def map(self) -> MapGraph:
        return self.d.map

    # --- prefill ------------------------------------------------------------
    def _prefill(self) -> None:
        """Spread /docs (the repo's *.md tree), /jokes and /discovery over
        the tapes at random, five files per tape at most."""
        files: dict[str, str] = {}
        root = Path(__file__).resolve().parents[1]
        for path in sorted(root.rglob("*.md")):
            if _SKIP_DIRS & set(path.relative_to(root).parts):
                continue
            files[f"/docs/{path.relative_to(root).as_posix()}"] = \
                path.read_text("utf-8")[:FILE_MAX_CHARS]
        for folder, mount in (("jokes", "/jokes"), ("discovery", "/discovery")):
            base = Path(__file__).parent / "data" / folder
            for path in sorted(base.glob("*.txt")):
                files[f"{mount}/{path.name}"] = \
                    path.read_text("utf-8")[:FILE_MAX_CHARS]
        names = list(files)
        self._rng.shuffle(names)
        for name in names:
            room = [t for t in self.tapes.values()
                    if len(t.files) < FILES_PER_TAPE]
            tape = self._rng.choice(room)  # prefill leaves lots of room
            tape.files[name] = files[name]

    # --- filesystem ---------------------------------------------------------
    def tape_of(self, path: str) -> Tape | None:
        for tape in self.tapes.values():
            if path in tape.files:
                return tape
        return None

    def loaded(self) -> list[Tape]:
        return [t for t in self.tapes.values() if t.loc[0] == "recorder"]

    def touch(self, recorder: str) -> None:
        self.recorder_used[recorder] = time.monotonic()

    def check_path(self, path: str) -> str | None:
        if not path.startswith("/"):
            return "absolute path expected (starts with /)"
        if len(path) > PATH_MAX_CHARS:
            return f"path longer than {PATH_MAX_CHARS} chars"
        return None

    def write(self, tape: Tape, path: str, content: str) -> str | None:
        """Set `path` on `tape` (overwrites, and relocates: the path is
        removed from every other tape first)."""
        if len(content) > FILE_MAX_CHARS:
            return f"content longer than {FILE_MAX_CHARS} chars"
        for other in self.tapes.values():
            other.files.pop(path, None)
        if path not in tape.files and len(tape.files) >= FILES_PER_TAPE:
            return f"tape {tape.id} is full ({FILES_PER_TAPE} files)"
        tape.files[path] = content
        return None

    def append(self, tape: Tape, path: str, chunk: str) -> str | None:
        old = tape.files[path]
        if len(old) + len(chunk) > FILE_MAX_CHARS:
            return (f"append would exceed {FILE_MAX_CHARS} chars "
                    f"({len(old)} + {len(chunk)})")
        tape.files[path] = old + chunk
        return None

    def listing(self) -> list[tuple[str, int, str, str]]:
        """(path, len, tape, node) sorted by path — every file, every tape,
        wherever the tape currently is (transit shows its destination)."""
        rows = [(path, len(content), tape.id, tape.node)
                for tape in self.tapes.values()
                for path, content in tape.files.items()]
        return sorted(rows)

    def pick_write_tape(self, path: str) -> Tape | None:
        """Where a new file should live: the tape already holding it, else a
        loaded tape with room, else the shelf tape with room nearest (hops)
        to any recorder."""
        existing = self.tape_of(path)
        if existing is not None:
            return existing
        for tape in sorted(self.loaded(), key=lambda t: t.id):
            if len(tape.files) < FILES_PER_TAPE:
                return tape
        hops = self._hops_to_recorder()
        room = [t for t in self.tapes.values()
                if t.loc[0] == "shelf" and len(t.files) < FILES_PER_TAPE]
        return min(room, key=lambda t: (hops.get(t.node, 99), t.id),
                   default=None)

    # --- missions -----------------------------------------------------------
    def request_tape(self, tape: Tape, on_event=None) -> Mission | None:
        """Bring `tape` into a recorder. None when it is loaded already (the
        caller proceeds immediately). `on_event(message)` gets progress
        lines, mission.on_done/on_error are settled by task callbacks."""
        if tape.loc[0] == "recorder":
            return None
        if tape.loc[0] == "transit":
            # shortcut: a concurrent fetch of the same tape is not supported,
            # retype the command once it lands
            raise RuntimeError(f"{tape.id} is already being fetched")
        recorder = self._pick_recorder()
        if recorder is None:
            raise RuntimeError("every recorder is busy with another fetch")
        mission = Mission(tape, recorder)
        mission.on_event = on_event
        occupied = next((t for t in self.loaded()
                         if t.node == recorder), None)
        refs: list[str] = []
        if occupied is not None:  # swap the loaded tape out first
            mission.displaced = occupied
            mission.slot = self._nearest_free_slot(recorder)
            if mission.slot is None:
                raise RuntimeError("no free shelf slot for the loaded tape")
            grab = self._submit(recorder, "grab")
            drop = self._submit(mission.slot[0], "drop", ref=[grab.id])
            mission.tasks[grab.id] = "swap_grab"
            mission.tasks[drop.id] = "swap_drop"
            self._slot_res[mission.slot] = occupied.id
            refs = [grab.id]
        fetch = self._submit(tape.node, "grab", ref=refs)
        load = self._submit(recorder, "drop", ref=[fetch.id])
        mission.tasks[fetch.id] = "fetch_grab"
        mission.tasks[load.id] = "fetch_drop"
        self._claims.add(recorder)
        for task_id in mission.tasks:
            self._by_task[task_id] = mission
        if mission.on_event is not None:
            swap = (f", swapping {mission.displaced.id} to "
                    f"{mission.slot[0]} slot {mission.slot[1]}"
                    if mission.displaced is not None else "")
            mission.on_event(f"fetching {tape.id} from {tape.node} "
                             f"to recorder {recorder}{swap}")
        return mission

    def on_task_done(self, task) -> None:
        """Dispatcher hook: advance the mission owning this task."""
        mission = self._by_task.get(task.id)
        if mission is None or mission.done:
            return
        role = mission.tasks[task.id]
        if task.status != "done":
            self._settle(mission, f"task {task.id} {task.status}: "
                                  f"fetch of {mission.tape.id} aborted")
            return
        if role == "swap_grab":
            mission.displaced.in_transit(mission.slot[0])
        elif role == "swap_drop":
            mission.displaced.at_shelf(*mission.slot)
            self._slot_res.pop(mission.slot, None)
        elif role == "fetch_grab":
            mission.tape.in_transit(mission.recorder)
        elif role == "fetch_drop":
            mission.tape.at_recorder(mission.recorder)
            self._settle(mission, None)

    def _settle(self, mission: Mission, error: str | None) -> None:
        mission.done = True
        self._claims.discard(mission.recorder)
        if mission.slot is not None and error is not None:
            self._slot_res.pop(mission.slot, None)  # the tape never moved
        for task_id in mission.tasks:
            self._by_task.pop(task_id, None)
        if error is not None and mission.on_error is not None:
            mission.on_error(error)
        elif error is None and mission.on_done is not None:
            mission.on_done()

    def _submit(self, node: str, action: str, ref: list[str] | None = None):
        return self.d.submit_task(node, priority=TAPE_PRIORITY,
                                  action=action, ref=ref)

    def _pick_recorder(self) -> str | None:
        """Oldest-unused rule: an empty recorder wins (never used = oldest),
        else the longest-ago-used one; claimed ones are not candidates."""
        free = [r for r in self.recorders
                if r not in self._claims
                and not any(t.node == r for t in self.loaded())]
        pool = free or [r for r in self.recorders if r not in self._claims]
        return min(pool, key=lambda r: (self.recorder_used[r], r),
                   default=None)

    def _nearest_free_slot(self, from_node: str) -> tuple[str, int] | None:
        """BFS over the static graph: the closest shelf node with a free
        slot (physical tapes + reservations), first slot first."""
        for node in self._bfs_order(from_node):
            if node not in self.shelves:
                continue
            for slot in range(SLOTS_PER_SHELF):
                if not self._slot_taken(node, slot):
                    return node, slot
        return None

    def _slot_taken(self, node: str, slot: int) -> bool:
        if (node, slot) in self._slot_res:
            return True
        return any(t.loc == ("shelf", node, slot) for t in self.tapes.values())

    def _bfs_order(self, start: str) -> list[str]:
        adj = self.map.neighbors()
        seen, order, wave = {start}, [], [start]
        while wave:
            order.extend(wave)
            nxt = []
            for node in wave:
                for neighbor in sorted(adj.get(node, ())):
                    if neighbor not in seen:
                        seen.add(neighbor)
                        nxt.append(neighbor)
            wave = nxt
        return order

    def _hops_to_recorder(self) -> dict[str, int]:
        adj = self.map.neighbors()
        dist: dict[str, int] = {r: 0 for r in self.recorders}
        wave = list(self.recorders)
        while wave:
            node = wave.pop(0)
            for neighbor in adj.get(node, ()):
                if neighbor not in dist:
                    dist[neighbor] = dist[node] + 1
                    wave.append(neighbor)
        return dist

    # --- snapshot -----------------------------------------------------------
    def snapshot(self) -> dict:
        shelves = {node: [False] * SLOTS_PER_SHELF for node in self.shelves}
        for tape in self.tapes.values():
            if tape.loc[0] == "shelf":
                shelves[tape.loc[1]][tape.loc[2]] = True
        recorders = {r: None for r in self.recorders}
        transit = []
        for tape in self.tapes.values():
            if tape.loc[0] == "recorder":
                recorders[tape.loc[1]] = tape.id
            elif tape.loc[0] == "transit":
                transit.append(tape.id)
        return {"shelves": shelves, "recorders": recorders,
                "transit": sorted(transit)}
