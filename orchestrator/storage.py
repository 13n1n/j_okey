"""Physical tape archive (pure logic, unit-tested).

- VirtualFS view over tapes: every file lives whole on one tape.
- Tape: 4096 symbols total, several files may share it (never split).
- Tapes sit on shelf cells (5 slots each); a recorder mounts one tape.
- All file operations need the file's tape mounted in a recorder;
  `list` works from metadata only (no mount needed).
- Queue mode (map without shelves/recorders): plain dict, same rules,
  ops are fulfilled by robot deliveries instead of tape logistics.
"""
from __future__ import annotations

import random
import re

CAPACITY = 4096
MAX_PATH = 128
PATH_RE = re.compile(r"^[A-Za-z0-9/]{1,128}$")
SHELF_SLOTS = 5

DOCS_MD = """# j_okey tape archive

## maps
- normal, hardcore: queue mode, no tape hardware, ops ride robots
- archive: 10 shelves x 5 tapes, 3 recorders

## console
- help: this text
- list: files as path, size, tape, position
- read <path>: print file
- write "<text>" <path>: quoted text may span spaces/newlines
- remove <path>: drop file, empty dirs vanish

## rules
- path: letters digits and / only, max 128 chars
- file max 4096 symbols, never split across tapes
- tape op needs the tape mounted in a recorder
- no tape mounted: a robot fetches one (0.5-1 s per take/drop)
- swap: old tape returned to its shelf while new one is fetched

## fleet
- W/S/A/D manual drive, Resume auto returns to path
- idle robots park after 5 s
"""

DOCS_ARCH = """# architecture brief

Dispatcher pod: mosquitto + orchestrator (plain python, VDA5050 master
control) + gui (FastAPI/WebSocket, pushes 40 Hz snapshots).

Robot pods: one per robot - ROS 2 Jazzy sim node (primitive programs,
collisions, 10 Hz state) + vda_bridge (rclpy <-> MQTT gateway, uagv/v2.0
topics, Last Will = OFFLINE).

Movement: routes are space-time A* plans forged to robots as one static
program (go forward 1 / turn +-90 / wait S parts); node/edge intervals
never overlap across robots, waits are scheduled, the executed tail is
released, and per-part events re-anchor the schedule to reality.
"""

DOCS_VDA = """# VDA5050 subset

Topics: uagv/v2.0/<mfg>/<sn>/order|state|connection|instantActions.
QoS 0 for order/state, QoS 1 for connection (retained).

order: orderId, nodes[{nodeId, sequenceId, nodePosition{x,y,theta}}],
edges[]. state: position, lastNodeId, driving, operatingMode, errors[].
instantActions: stop, resume, manualDrive(direction,durationMs),
injectFault, clearFault. Deviations: explicit startNodeId/endNodeId on
edges, stop wipes the order, custom action types are allowed by spec.
"""

DOCS_OPS = """# fleet operations SOP

Before spawning robots check free parking cells. Spawned robots join the
fleet automatically via their state messages. Fault drill: Simulate stuck
in the inspector, watch the orchestrator block that node, Clear fault to
return the robot to service. Collision drill: robots within 1 m stop and
the later arrival backs off for 10 s.

Dark workshop: on the archive map idle couriers wander between far nodes;
station cells (shelf, recorder, parking) are excluded from wandering.
Queue maps: file ops ride robots to random nodes; events scale with fleet
size; pause events and robots park after 5 s idle.
"""

DOCS_TAPES = """# tape handling manual

Tapes live on shelf cells, five slots each. A tape holds 4096 symbols
total; files never split, so a new file needs a tape with enough free
space - the widest tape wins. Overwrites must fit on the file's own tape.

Recorders: the oldest-used free recorder is chosen for each mount; tapes
already mounted serve reads without logistics. A tape change is two
parallel missions: return the old tape home, fetch the new one; the mount
waits until the recorder is empty. Transit tapes are carried by robots
and show as transit in the list.
"""

CORPUS = [DOCS_MD, DOCS_ARCH, DOCS_VDA, DOCS_OPS, DOCS_TAPES]


class StorageError(Exception):
    pass


def tokenize(line: str) -> list[str]:
    """Split on whitespace; quotes (single/double) join spaces and newlines."""
    tokens, cur, quote = [], [], None
    for ch in line:
        if quote:
            if ch == quote:
                quote = None
            else:
                cur.append(ch)
        elif ch in "\"'":
            quote = ch
        elif ch.isspace():
            if cur:
                tokens.append("".join(cur))
                cur = []
        else:
            cur.append(ch)
    if quote:
        raise StorageError("unterminated quote")
    if cur:
        tokens.append("".join(cur))
    return tokens


def norm_path(path: str) -> str:
    if not PATH_RE.match(path or ""):
        raise StorageError(
            f"bad path '{path[:MAX_PATH]}': only letters, digits and '/', max {MAX_PATH} chars")
    if not path.startswith("/"):
        path = "/" + path
    return path.rstrip("/") or "/"


def check_size(text: str) -> str:
    if len(text) > CAPACITY:
        raise StorageError(f"file too large: {len(text)} > {CAPACITY} symbols")
    return text


class Tape:
    def __init__(self, tid: str, home: str):
        self.id = tid
        self.home = home
        self.files: dict[str, str] = {}

    def used(self) -> int:
        return sum(len(c) for c in self.files.values())

    def free(self) -> int:
        return CAPACITY - self.used()


class Storage:
    def __init__(self, graph, seed: int | None = None):
        self.graph = graph
        self.shelf_nodes = sorted(n for n, d in graph.nodes.items() if d["type"] == "shelf")
        self.recorder_nodes = sorted(n for n, d in graph.nodes.items() if d["type"] == "recorder")
        self.storage_mode = bool(self.shelf_nodes) and bool(self.recorder_nodes)
        self.shelves: dict[str, list[str]] = {n: [] for n in self.shelf_nodes}
        self.tapes: dict[str, Tape] = {}
        self.recorders: dict[str, str | None] = {n: None for n in self.recorder_nodes}
        self.recorder_last_use: dict[str, int] = {}  # node -> use sequence no
        self.use_seq = 0
        self.plain_files: dict[str, str] = {}  # queue mode
        rng = random.Random(seed)
        if self.storage_mode:
            self._init_tapes(rng)
            self._prefill(rng)

    def _init_tapes(self, rng) -> None:
        i = 0
        for shelf in self.shelf_nodes:
            for _ in range(SHELF_SLOTS):
                tid = f"tape-{i:02d}"
                self.tapes[tid] = Tape(tid, shelf)
                self.shelves[shelf].append(tid)
                i += 1

    def _prefill(self, rng) -> None:
        words = ["readme", "notes", "log", "tape", "index", "docs", "data", "cfg",
                 "inv", "map", "plan", "sys", "old", "arc", "tmp"]
        touched = rng.sample(self.shelf_nodes,
                             min(len(self.shelf_nodes), rng.randint(3, 6)))
        used_paths: set[str] = set()
        for shelf in touched:
            for _ in range(rng.randint(1, 3)):
                tape = self.tapes[rng.choice(self.shelves[shelf])]
                if tape.free() <= 10:
                    continue
                for _ in range(50):  # find a fresh path
                    path = "/" + "/".join(rng.sample(words, rng.randint(1, 2)) +
                                          [rng.choice(words) + str(rng.randint(0, 99))])
                    if path not in used_paths:
                        break
                else:
                    continue
                doc = CORPUS[rng.randrange(len(CORPUS))]  # varied contents
                start = rng.randrange(len(doc))
                length = min(rng.randint(80, 1500), tape.free())
                tape.files[path] = doc[start:start + length]
                used_paths.add(path)

    # --- catalog (metadata only, no mount needed) -------------------------
    def catalog(self) -> list[dict]:
        if not self.storage_mode:
            return [{"path": p, "size": len(c), "tape": "-", "pos": "-"}
                    for p, c in sorted(self.plain_files.items())]
        rows = []
        for tape in self.tapes.values():
            pos = self.tape_position(tape.id)
            for p, c in tape.files.items():
                rows.append({"path": p, "size": len(c), "tape": tape.id, "pos": pos})
        return sorted(rows, key=lambda r: r["path"])

    def tape_position(self, tape_id: str) -> str:
        """Map node name where the tape sits, or 'transit' while carried."""
        for node, mounted in self.recorders.items():
            if mounted == tape_id:
                return node
        for node, tapes in self.shelves.items():
            if tape_id in tapes:
                return node
        return "transit" if tape_id in self.tapes else "-"

    def tape_of(self, path: str) -> Tape | None:
        for tape in self.tapes.values():
            if path in tape.files:
                return tape
        return None

    # --- recorder choice ---------------------------------------------------
    def pick_recorder(self, busy: set[str] | None = None) -> str:
        """Oldest-used recorder wins (LRU): mounts spread across stations."""
        busy = busy or set()
        free = [n for n in self.recorder_nodes if n not in busy]
        if not free:
            raise StorageError("all recorders busy")
        return min(free, key=lambda n: self.recorder_last_use.get(n, -1))

    def shelf_with_slot(self, prefer: str | None = None) -> str:
        if prefer and len(self.shelves.get(prefer, [])) < SHELF_SLOTS:
            return prefer
        for node in self.shelf_nodes:
            if len(self.shelves[node]) < SHELF_SLOTS:
                return node
        raise StorageError("all shelves full")

    # --- operation planning -------------------------------------------------
    def plan(self, op: str, path: str, text: str = "",
             busy_recorders: set[str] | None = None) -> dict:
        """Returns {"tape", "recorder", "missions": [{kind, tape}]}.
        mission kinds: fetch (shelf -> recorder, then mount),
        return (recorder -> shelf). Raises StorageError on bad requests.
        busy_recorders: stations with in-flight fetches - avoided when
        picking where to mount, so queued tasks don't pile onto swaps."""
        if op in ("read", "remove"):
            tape = self._existing_tape(path)
        elif op == "write":
            check_size(text)
            tape = self.tape_of(path)
            if tape is not None:  # overwrite must fit on its own tape
                if tape.free() + len(tape.files[path]) < len(text):
                    raise StorageError(f"{tape.id} has no room for overwrite")
            elif self.storage_mode:
                tape = self._widest_tape(len(text))
                if tape is None:
                    raise StorageError("no tape has room for this file")
            else:
                tape = None  # queue mode: plain dict, no tapes
        else:
            raise StorageError(f"unknown op {op}")

        missions: list[dict] = []
        recorder = None
        if self.storage_mode:
            mounted_at = self.recorder_mounted(tape.id)
            if mounted_at is not None:  # already in a recorder: no logistics
                recorder = mounted_at
            else:
                recorder = self.pick_recorder(busy_recorders)
                mounted = self.recorders[recorder]
                if mounted != tape.id:
                    if mounted is not None:
                        missions.append({"kind": "return", "tape": mounted})
                    missions.append({"kind": "fetch", "tape": tape.id})
        return {"tape": tape.id if tape else None, "recorder": recorder, "missions": missions}

    def _existing_tape(self, path: str) -> Tape:
        if self.storage_mode:
            tape = self.tape_of(path)
            if tape is None:
                raise StorageError(f"no such file: {path}")
            return tape
        if path not in self.plain_files:
            raise StorageError(f"no such file: {path}")
        return Tape("-", "-")  # placeholder, queue mode

    def _widest_tape(self, size: int) -> Tape | None:
        free = [t for t in self.tapes.values() if t.free() >= size]
        return max(free, key=lambda t: t.free()) if free else None

    # --- physical tape moves (called by the director on handling events) ----
    def take_from_shelf(self, tape_id: str) -> None:
        for tapes in self.shelves.values():
            if tape_id in tapes:
                tapes.remove(tape_id)
                return
        raise StorageError(f"{tape_id} not on any shelf")

    def drop_to_shelf(self, tape_id: str) -> None:
        tape = self.tapes[tape_id]
        shelf = self.shelf_with_slot(tape.home)
        self.shelves[shelf].append(tape_id)

    def unmount(self, recorder: str) -> str:
        tape_id = self.recorders[recorder]
        if tape_id is None:
            raise StorageError(f"recorder {recorder} has no tape")
        self.recorders[recorder] = None
        return tape_id

    def mount(self, recorder: str, tape_id: str) -> None:
        if self.recorders[recorder] is not None:
            raise StorageError(f"recorder {recorder} still occupied")
        self.recorders[recorder] = tape_id
        self.use_seq += 1
        self.recorder_last_use[recorder] = self.use_seq

    def recorder_mounted(self, tape_id: str) -> str | None:
        for node, mounted in self.recorders.items():
            if mounted == tape_id:
                return node
        return None

    # --- op application (after missions) ------------------------------------
    def apply(self, op: str, path: str, text: str = "", tape_id: str | None = None) -> list[str]:
        if op == "read":
            content = self._read(path)
            return content.splitlines() or [""]
        if op == "remove":
            self._remove(path)
            return [f"removed {path}"]
        if op == "write":
            self._write(path, text, tape_id)
            return [f"wrote {len(text)} symbols -> {path}"]
        raise StorageError(f"unknown op {op}")

    def _read(self, path: str) -> str:
        if self.storage_mode:
            tape = self._existing_tape(path)
            return tape.files.get(path, "")
        return self.plain_files.get(path, "")

    def _write(self, path: str, text: str, tape_id: str | None = None) -> None:
        check_size(text)
        if self.storage_mode:
            tape = self.tape_of(path)
            if tape is None:  # new file: goes on the tape the director mounted
                if not tape_id or tape_id not in self.tapes:
                    raise StorageError("internal: no tape selected for new file")
                tape = self.tapes[tape_id]
            tape.files[path] = text
        else:
            self.plain_files[path] = text

    def _remove(self, path: str) -> None:
        if self.storage_mode:
            tape = self._existing_tape(path)
            del tape.files[path]
            # implicit directories vanish when their last file goes
        else:
            self._existing_tape(path)
            del self.plain_files[path]

    # --- snapshot for GUI ----------------------------------------------------
    def info(self) -> dict:
        return {
            "storage_mode": self.storage_mode,
            "shelves": {n: len(t) for n, t in self.shelves.items()},
            "recorders": [{"node": n, "tape": t} for n, t in self.recorders.items()],
            "tapes": len(self.tapes),
        }
