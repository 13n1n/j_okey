"""Factory tests: the podman command line (mocked subprocess)."""
import pytest

from lib.models import MapGraph
from server.dispatcher import Dispatcher
from server.robots_factory import PodmanRobotFactory
from server.transport import MemoryTransport

MAP = MapGraph.load("map/normal.json")


def make_dispatcher() -> Dispatcher:
    import uuid
    return Dispatcher(f"fac-{uuid.uuid4().hex[:6]}", MAP, MemoryTransport())


@pytest.fixture
def calls(monkeypatch):
    calls = []

    def fake_run(cmd, **kwargs):
        calls.append(cmd)
        return type("R", (), {"returncode": 0, "stderr": ""})()

    monkeypatch.setattr("server.robots_factory.subprocess.run", fake_run)
    return calls


def test_create_runs_labelled_container(calls, monkeypatch):
    monkeypatch.delenv("PODMAN_URL", raising=False)
    d = make_dispatcher()
    factory = PodmanRobotFactory(d, MAP)
    factory.create("rob", "n00")
    cmd = calls[-1]
    assert cmd[:2] == ["podman", "run"]
    assert "--label" in cmd and cmd[cmd.index("--label") + 1] == "j_okey=1"
    assert cmd[cmd.index("--name") + 1] == "rob"
    assert cmd[cmd.index("--network") + 1] == "j_okey"
    assert "j_okey/ros:jazzy" in cmd
    params = [cmd[i + 1] for i, t in enumerate(cmd) if t == "-p"]
    assert "robot_name:=rob" in params
    assert "init_x:=0.5" in params and "init_y:=4.5" in params
    assert d.serials() == ["rob"]  # registered before its first telemetry


def test_create_uses_podman_socket_url(calls, monkeypatch):
    monkeypatch.setenv("PODMAN_URL", "unix:///run/podman/podman.sock")
    d = make_dispatcher()
    PodmanRobotFactory(d, MAP).create("rob", "n22")
    assert calls[-1][:3] == ["podman", "--url", "unix:///run/podman/podman.sock"]


def test_create_failure_raises(monkeypatch):
    def failing_run(cmd, **kwargs):
        return type("R", (), {"returncode": 125, "stderr": "boom"})()

    monkeypatch.setattr("server.robots_factory.subprocess.run", failing_run)
    d = make_dispatcher()
    with pytest.raises(RuntimeError, match="boom"):
        PodmanRobotFactory(d, MAP).create("rob", "n22")
    assert d.serials() == []  # failed spawn leaves no record


def test_destroy_removes_container_and_record(calls):
    d = make_dispatcher()
    factory = PodmanRobotFactory(d, MAP)
    factory.create("rob", "n22")
    factory.destroy("rob")
    assert calls[-1][-3:] == ["rm", "-f", "rob"]
    assert d.serials() == []
