"""Per-process resource telemetry: CPU % (of one core), RSS MB, uptime.

Every long-running component self-reports on j_okey/telemetry/<container>.
psutil is the only dependency; sampling never raises into the caller.
"""
from __future__ import annotations

import threading
import time


def sample_process(proc=None) -> dict:
    import psutil

    p = proc or psutil.Process()
    return {
        "cpu_pct": round(p.cpu_percent(interval=None), 1),
        "mem_mb": round(p.memory_info().rss / 2**20, 1),
        "uptime_s": int(time.time() - p.create_time()),
    }


class ProcStatsSampler(threading.Thread):
    """Samples every `interval` s; callback runs in this thread (must be
    thread-safe, e.g. paho publish). Also keeps the latest sample in
    `.latest` for pull-style consumers."""

    def __init__(self, interval: float = 1.0, callback=None):
        super().__init__(daemon=True, name="procstats")
        self.interval = interval
        self.callback = callback or (lambda d: None)
        self.latest: dict = {}
        try:  # hold one Process: cpu_percent bookkeeping is per-instance
            import psutil
            self._proc = psutil.Process()
            self._proc.cpu_percent(interval=None)
        except Exception:
            self._proc = None

    def run(self) -> None:
        while True:
            time.sleep(self.interval)
            try:
                self.latest = sample_process(self._proc)
                self.callback(self.latest)
            except Exception:
                pass
