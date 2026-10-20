# Tape archive scenario (map: `archive`)

The `archive` map mirrors the easy warehouse: 10 tape shelves along the top
and bottom walls, 3 recorders as dead-end cells on the left, parking on the
right, one full corridor through the middle row.

## Model

- **Tape**: 4096 symbols total capacity; several files may share a tape but
  a file is never split - writing needs a tape whose free space fits the
  whole file (max file size 4096).
- **Shelf**: holds up to 5 tapes; drawn as a violet square with the current
  tape count in the top-right corner.
- **Recorder**: mounts exactly one tape; drawn as a diamond with a dark dot
  when a tape is inserted.
- **Filesystem**: POSIX-ish paths, `[A-Za-z0-9/]` only, max 128 chars.
  Directories are implicit and vanish when their last file is removed.
  Catalog metadata (path, size, tape id) is always available without
  mounting - the tape contents themselves are not.

## Console (GUI tab)

Bottom-line terminal tabs (xterm.js, vendored in `gui/static/vendor/`),
`+` spawns another terminal. Up/Down arrows recall this terminal's command
history (session only, not persisted).

| command | args | notes |
|---|---|---|
| `help` | - | command list |
| `list` | - | every file: path, size, tape, position (map node holding the tape, or `transit` while a robot carries it) |
| `read` | path | prints content |
| `write` | "<text>" path | text first; quotes join spaces/newlines |
| `remove` | path | deletes file, prunes empty dirs |

Quotes may be single or double; unterminated quotes are an error. Enter
sends, Shift+Enter inserts a newline (inside the quoted text).

## Robot logistics

Every tape-touching op needs the file's tape mounted. If it is not:

1. the requesting terminal sleeps (`[sleeping: fetching tape ...]`)
2. if the recorder holds a different tape, the swap is decomposed into two
   parallel missions: **return** the old tape to its home shelf and
   **fetch** the new one; with one robot they serialize, the mount waits
   for the recorder to be empty
3. the closest idle robot (BFS hop distance, brute-forced over the fleet)
   drives to the shelf, takes the tape (0.5-1 s), drives to the recorder,
   mounts it (0.5-1 s), the op applies and the terminal wakes up

Recorder choice: the recorder used longest ago wins (LRU), never-used
first; recorders with a fetch already in flight are skipped, so queued
tasks spread across stations instead of stacking swaps on one.

## Queue mode (maps without shelves/recorders)

`normal` and `hardcore` have no tape hardware: ops run against a plain
in-memory FS, but every op still becomes a **delivery task** - a robot
drives to a random path node (0.5-1 s handling) before the op applies.

- queued task count, **spawn event** and **play/pause events** buttons sit
  above *Add robot* in the fleet view
- auto-events (paused by default on `archive`, playing by default
  elsewhere) generate random read/write/remove ops at a rate scaled by the
  robot count
- idle robots park at a free parking cell after 5 s (dark-workshop
  wandering runs only on the archive map, where couriers stay busy)

## Initial data

Several tapes are filled randomly at world load (3-6 shelves, 1-3 files
each): paths and contents are random slices of the built-in brief
documentation (see `orchestrator/storage.py`, `DOCS_MD`) - every map load
is a different puzzle.
