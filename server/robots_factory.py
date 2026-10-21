"""How POST /api/robots materializes a robot, and how
DELETE /api/robots/{serial} terminates one.

PodmanRobotFactory: one rootless-podman container per robot (the ROS2 node
with the embedded MQTT client), started directly through the podman socket
mounted into the server container; destroy -> podman rm -f.

Beyond single-robot lifecycle: stats() feeds the statistics page (pod name,
CPU/RAM free, uptime/downtime) and cleanup() is the graceful-exit sweep —
every j_okey-labelled container/pod is removed when the server closes down.
"""
import json
import os
import subprocess
import time

LABEL = "j_okey=1"


def _run(cmd: list[str]) -> str:
    result = subprocess.run(cmd, capture_output=True, text=True, timeout=60)
    if result.returncode != 0:
        raise RuntimeError(f"{' '.join(cmd[:4])} failed: {result.stderr.strip()[:300]}")
    return result.stdout


def _free(percent: str | None) -> float | None:
    """'86.96%' -> 13.0 (percent FREE); None when podman reported nothing."""
    try:
        return round(100.0 - float((percent or "").strip().rstrip("%")), 1)
    except ValueError:
        return None


def _duration(seconds: float) -> str:
    seconds = max(0, int(seconds))
    h, rem = divmod(seconds, 3600)
    m, s = divmod(rem, 60)
    return f"{h}h {m:02d}m {s:02d}s"


class PodmanRobotFactory:
    def __init__(self, dispatcher, map_graph, map_name: str = "normal",
                 mqtt_host: str = "mosquitto"):
        self._dispatcher = dispatcher
        self.map = map_graph
        self.map_name = map_name
        self.mqtt_host = mqtt_host
        self.image = os.environ.get("ROBOT_IMAGE", "j_okey/ros:jazzy")
        self.network = os.environ.get("NET_NAME", "j_okey")

    @classmethod
    def _podman(cls) -> list[str]:
        url = os.environ.get("PODMAN_URL")
        return ["podman", "--url", url] if url else ["podman"]

    @classmethod
    def _labelled(cls) -> list[dict]:
        rows = _run(cls._podman() + ["ps", "-a", "--filter", f"label={LABEL}",
                                     "--format", "json"])
        return [r for r in json.loads(rows or "[]") if not r.get("IsInfra")]

    def create(self, serial: str, node_id: str) -> None:
        node = self.map.node(node_id)
        result = subprocess.run(
            self._podman() + [
                "run", "-d", "--name", serial, "--label", "j_okey=1",
                "--network", self.network, "--cpus", "1", "--memory", "128m",
                self.image,
                "python3", "/app/robot_sim/node.py", "--ros-args",
                "-p", f"robot_name:={serial}",
                "-p", f"map_file:=/app/map/{self.map_name}.json",
                "-p", f"init_x:={node.x}",
                "-p", f"init_y:={node.y}",
                "-p", f"mqtt_host:={self.mqtt_host}",
            ],
            capture_output=True, text=True, timeout=120)
        if result.returncode != 0:
            raise RuntimeError(f"podman run failed: {result.stderr.strip()[:500]}")
        self._dispatcher.register(serial, node_id)

    def destroy(self, serial: str) -> None:
        subprocess.run(self._podman() + ["rm", "-f", serial],
                       capture_output=True, timeout=60)
        self._dispatcher.remove_robot(serial)

    # --- fleet-host duties (no robot record needed) -------------------------
    @classmethod
    def stats(cls) -> list[dict]:
        """Statistics page rows: every labelled pod of any generation."""
        live = {r["Names"][0]: r for r in cls._labelled()}
        usage = {}
        running = [n for n, r in live.items() if r.get("State") == "running"]
        if running:
            rows = _run(cls._podman() + ["stats", "--no-stream", "--format", "json",
                                         *running])
            usage = {u["name"]: u for u in json.loads(rows or "[]")}
        now = time.time()
        return [{
            "pod": name,
            "cpuFreePct": _free(usage.get(name, {}).get("cpu_percent")),
            "ramFreePct": _free(usage.get(name, {}).get("mem_percent")),
            "running": r.get("State") == "running",
            "uptime": _duration(now - (r.get("StartedAt", now) if r.get("State") == "running"
                                       else r.get("ExitedAt", now))),
        } for name, r in sorted(live.items())]

    @classmethod
    def cleanup(cls) -> None:
        """Graceful exit: remove every spawned robot container/pod (label
        sweep, so orphans from a crashed server go too) — all in parallel,
        3 s stop grace each, so the whole sweep fits compose's shutdown
        budget. An infra-only pod still reports Running, so pods are judged
        by their container count: <= 1 (or not Running) = an emptied shell
        -> removed; the server's own compose pod still holds the server ->
        spared."""
        base = cls._podman()
        ids = [r["Id"] for r in cls._labelled()]
        if ids:
            cls._rm_parallel([base + ["rm", "-f", "-t", "3", i] for i in ids])
        pods = _run(base + ["pod", "ps", "--filter", f"label={LABEL}",
                            "--format", "json"])
        dead = [p["Name"] for p in json.loads(pods or "[]")
                if p.get("Status") != "Running" or len(p.get("Containers", [])) <= 1]
        if dead:
            cls._rm_parallel([base + ["pod", "rm", "-f", "-t", "3", n] for n in dead])

    @staticmethod
    def _rm_parallel(cmds: list[list[str]]) -> None:
        """shortcut: parallel best-effort removal; failures are ignored —
        shutdown must always complete."""
        procs = [subprocess.Popen(cmd, stdout=subprocess.DEVNULL,
                                  stderr=subprocess.DEVNULL) for cmd in cmds]
        for p in procs:
            try:
                p.wait(timeout=30)
            except subprocess.TimeoutExpired:
                p.kill()
