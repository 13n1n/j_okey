"""The 'unstable link' demo: per-robot TCP flapping via iptables inside the
broker container. While on, a daemon thread per robot installs (for
WINDOW seconds of every PERIOD) an INPUT REJECT-with-RST rule for the
robot pod's IP: the pod's live MQTT stream is torn and new handshakes are
refused, so its link duty-cycles between dead and alive. QoS 1 traffic
survives through persistent sessions + fast reconnects (transport.py,
runtime.py); a QoS 0 message sent into a dead window is gone — that
contrast is the demo. The server's own shared stream is never touched.

Ops plumbing mirrors robots_factory: the server exec's iptables inside
the broker container through the podman socket (BROKER_CONTAINER, needs
the broker image built with iptables + NET_ADMIN — see Containerfile).
Nothing here may raise: a demo knob must not kill a request or a thread.
"""
import os
import threading

from server.robots_factory import PodmanRobotFactory, _run

WINDOW = float(os.environ.get("LINK_FLAP_WINDOW_S", "5"))  # s: link dead
PERIOD = float(os.environ.get("LINK_FLAP_PERIOD_S", "10"))  # s: flap cycle

_flaps: dict[str, tuple[threading.Event, threading.Thread]] = {}
_ips: dict[str, str] = {}  # serial -> last known pod IP (rule cleanup must
# still work after the pod itself is gone)
_lock = threading.Lock()


def _pod_ip(serial: str) -> str | None:
    net = os.environ.get("NET_NAME", "j_okey")
    try:
        out = _run(PodmanRobotFactory._podman() + ["inspect", "--format",
                                f"{{{{.NetworkSettings.Networks.{net}.IPAddress}}}}",
                                serial]).strip()
    except Exception:  # noqa: BLE001 - pod down / podman hiccup: skip cycle
        return _ips.get(serial)
    if out:
        _ips[serial] = out
    return _ips.get(serial)


def _rule(serial: str, install: bool) -> None:
    ip = _pod_ip(serial)
    if ip is None:
        return
    cmd = PodmanRobotFactory._podman() + ["exec",
                       os.environ.get("BROKER_CONTAINER", "mosquitto"),
                       "iptables", "-I" if install else "-D", "INPUT",
                       "-s", f"{ip}/32", "-p", "tcp",
                       "-j", "REJECT", "--reject-with", "tcp-reset"]
    try:
        _run(cmd)
    except Exception:  # noqa: BLE001
        pass


def _flap_loop(serial: str, stop: threading.Event) -> None:
    window = max(0.05, min(WINDOW, PERIOD / 2.0))  # env-nonsense guard
    while not stop.is_set():
        _rule(serial, install=True)
        if not stop.wait(window):
            stop.wait(max(0.0, PERIOD - window))
        _rule(serial, install=False)
    _rule(serial, install=False)  # always leave the link up


def _retire(serial: str, entry: tuple[threading.Event, threading.Thread]) -> None:
    stop, thread = entry
    stop.set()
    try:
        thread.join(timeout=5.0)
    except RuntimeError:  # registered but not yet started: its loop sees the
        pass  # set event and exits on the first check
    _rule(serial, install=False)


class LinkFlapper:
    """API-facing knob: one instance per request (mirrors PodmanRobotFactory),
    the flap threads themselves are module-level."""

    def __init__(self, dispatcher) -> None:
        self._dispatcher = dispatcher

    def toggle(self, serial: str, on: bool) -> None:
        """Flip the robot's 'unstable' flag (snapshot/UI) and start/stop its
        flapping thread. Unknown serial -> ValueError (404 at the API)."""
        with self._dispatcher._lock:
            robot = self._dispatcher.map.robots.get(serial)
            if robot is None:
                raise ValueError(f"no such robot {serial!r}")
            robot.unstable = on
        with _lock:
            entry = _flaps.pop(serial, None)
        if entry is not None:  # an old flapper for this serial: retire it
            _retire(serial, entry)  # (it may have died mid-window)
        if on:
            stop = threading.Event()
            thread = threading.Thread(target=_flap_loop, args=(serial, stop),
                                      daemon=True, name=f"link-flap-{serial}")
            with _lock:
                _flaps[serial] = (stop, thread)
            thread.start()

    @classmethod
    def stop(cls, serial: str) -> None:
        with _lock:
            entry = _flaps.pop(serial, None)
        if entry is not None:
            _retire(serial, entry)

    @classmethod
    def stop_all(cls) -> None:
        with _lock:
            entries = dict(_flaps)
            _flaps.clear()
        for serial, entry in entries.items():
            _retire(serial, entry)
