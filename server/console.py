"""Tape console: a per-session shell over the TapeStore (read/cat,
write/tee, append/tea, list/ls/tree). Sessions live in RAM on the
dispatcher (`dispatcher.console`), one per open terminal, and are driven
line-by-line over REST: POST /api/console feeds one input line and returns
what it produced synchronously; GET /api/console/{id} drains the rest —
progress and results of tape fetches, which complete when their robots do.

`write` without a content argument switches the session into interactive
mode: every following line becomes file content (the `> ` prompt), an empty
line finalizes the write, Ctrl+C (the \x03 line) cancels it. Quoted
arguments ("…" or '…') count as one argument with spaces inside.
"""
from collections import deque

from server.tapes import FILE_MAX_CHARS

READ = {"read", "cat"}
WRITE = {"write", "tee"}
APPEND = {"append", "tea"}
LIST = {"list", "ls", "tree"}
CANCEL = "\x03"  # Ctrl+C from the terminal


class Session:
    def __init__(self, sid: str) -> None:
        self.id = sid
        self.mode = "shell"  # 'shell' | 'write'
        self.write_path = ""
        self.write_lines: list[str] = []
        self.out: deque[str] = deque()
        self.pending = 0  # tape fetches in flight for this session


def tokenize(line: str) -> list[str]:
    """Split on spaces; "…" and '…' keep spaces as one argument (an empty
    quoted string is an argument too)."""
    tokens, cur, quote, quoted = [], "", None, False
    for ch in line:
        if quote:
            if ch == quote:
                quote = None
            else:
                cur += ch
        elif ch in "\"'":
            quote = ch
            quoted = True
        elif ch in " \t":
            if cur or quoted:
                tokens.append(cur)
                cur, quoted = "", False
        else:
            cur += ch
    if cur or quoted:
        tokens.append(cur)
    return tokens


class ConsoleService:
    def __init__(self, dispatcher) -> None:
        self.d = dispatcher
        self.store = dispatcher.tapes
        self.sessions: dict[str, Session] = {}

    # --- API ------------------------------------------------------------------
    def feed(self, sid: str, line: str) -> dict:
        """One input line -> {mode, output}: shell command or write-mode
        content. Async results land in session.out (see poll)."""
        with self.d._lock:
            session = self.sessions.setdefault(sid, Session(sid))
            if line == CANCEL:
                output = self._cancel(session)
            elif session.mode == "write":
                output = self._write_line(session, line)
            else:
                output = self._shell(session, line)
            return {"mode": session.mode, "output": output}

    def poll(self, sid: str) -> dict:
        with self.d._lock:
            session = self.sessions.setdefault(sid, Session(sid))
            lines = list(session.out)
            session.out.clear()
            return {"mode": session.mode, "busy": session.pending > 0,
                    "output": lines}

    # --- input lines ------------------------------------------------------------
    def _cancel(self, session: Session) -> list[str]:
        if session.mode == "write":
            session.mode = "shell"
            session.write_path = ""
            session.write_lines = []
            return ["write cancelled"]
        return []

    def _write_line(self, session: Session, line: str) -> list[str]:
        if line == "":  # finalize: empty line included, no `> ` prefixes
            content = "\n".join(session.write_lines) + "\n"
            path = session.write_path
            session.mode = "shell"
            session.write_path, session.write_lines = "", []
            return self._start_write(session, path, content)
        session.write_lines.append(line)
        return []

    def _shell(self, session: Session, line: str) -> list[str]:
        tokens = tokenize(line)
        if not tokens:
            return []
        cmd, args = tokens[0].lower(), tokens[1:]
        if cmd in READ:
            return (self._usage(cmd, "read <path>", len(args) != 1)
                    or self._start_read(session, args[0]))
        if cmd in WRITE:
            if len(args) == 1:
                return self._enter_write(session, args[0])
            if len(args) == 2:
                return self._start_write(session, args[0], args[1])
            return [f"usage: {cmd} <path> [content]"]
        if cmd in APPEND:
            return (self._usage(cmd, "append <path> <content>", len(args) != 2)
                    or self._start_append(session, args[0], args[1]))
        if cmd in LIST:
            return self._usage(cmd, "list", len(args) != 0) or self._list()
        return [f"unknown command: {cmd}"]

    @staticmethod
    def _usage(cmd: str, form: str, bad: bool) -> list[str] | None:
        return [f"usage: {form}"] if bad else None

    def _enter_write(self, session: Session, path: str) -> list[str]:
        if err := self.store.check_path(path):
            return [err]
        session.mode = "write"
        session.write_path = path
        session.write_lines = []
        return [f"writing {path}: end with an empty line (Ctrl+C cancels)"]

    # --- operations ------------------------------------------------------------
    def _start_read(self, session: Session, path: str) -> list[str]:
        tape = self.store.tape_of(path)
        if tape is None:
            return [f"no such file: {path}"]
        if tape.loc[0] == "recorder":
            return self._read_out(session, path, tape.loc[1])
        self._mission(session, tape, lambda: self._read_out(
            session, path, tape.loc[1]))
        return []

    def _read_out(self, session: Session, path: str, recorder: str) -> list[str]:
        self.store.touch(recorder)
        content = self.store.tape_of(path).files[path]
        return content.splitlines() or [""]

    def _start_write(self, session: Session, path: str,
                     content: str) -> list[str]:
        if err := self.store.check_path(path):
            return [err]
        if len(content) > FILE_MAX_CHARS:
            return [f"content longer than {FILE_MAX_CHARS} chars"]
        tape = self.store.pick_write_tape(path)
        if tape is None:
            return ["every tape is full"]
        if tape.loc[0] == "recorder":
            return self._write_out(session, path, content, tape)
        self._mission(session, tape, lambda: self._write_out(
            session, path, content, tape))
        return []

    def _write_out(self, session: Session, path: str, content: str,
                   tape) -> list[str]:
        self.store.touch(tape.loc[1])
        if err := self.store.write(tape, path, content):
            return [err]
        return [f"wrote {len(content)} chars to {path} on tape {tape.id}"]

    def _start_append(self, session: Session, path: str,
                      chunk: str) -> list[str]:
        tape = self.store.tape_of(path)
        if tape is None:
            return [f"no such file: {path}"]
        if tape.loc[0] == "recorder":
            return self._append_out(session, path, chunk, tape)
        self._mission(session, tape, lambda: self._append_out(
            session, path, chunk, tape))
        return []

    def _append_out(self, session: Session, path: str, chunk: str,
                    tape) -> list[str]:
        self.store.touch(tape.loc[1])
        if err := self.store.append(tape, path, chunk):
            return [err]
        return [f"appended {len(chunk)} chars to {path} "
                f"({len(tape.files[path])} total)"]

    def _list(self) -> list[str]:
        rows = self.store.listing()
        head = f"{'file':<129} {'len':>5} {'tape':>3} node"
        lines = [head] + [
            f"{path:<129} {length:>5} {tape:>3} {node}"
            for path, length, tape, node in rows]
        return lines or [head, "(no files)"]

    # --- async glue ---------------------------------------------------------------
    def _mission(self, session: Session, tape, finish) -> None:
        """Fetch `tape` into a recorder; run `finish` (-> output lines) when
        it is loaded, print the error when the choreography aborts."""
        def progress(message: str) -> None:
            session.out.append(message)

        def on_done() -> None:
            session.pending -= 1
            session.out.extend(finish())

        def on_error(message: str) -> None:
            session.pending -= 1
            session.out.append(message)

        session.pending += 1
        try:
            mission = self.store.request_tape(tape, on_event=progress)
        except RuntimeError as e:
            session.pending -= 1
            session.out.append(str(e))
            return
        if mission is not None:
            mission.on_done = on_done
            mission.on_error = on_error
        else:  # was loaded already (race lost with another fetch): finish now
            session.pending -= 1
            session.out.extend(finish())
