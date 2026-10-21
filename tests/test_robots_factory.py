"""Factory tests: the podman command line (mocked subprocess)."""
import json
import time
import uuid

import pytest

from lib.models import MapGraph
from server.dispatcher import Dispatcher
from server.robots_factory import PodmanRobotFactory

MAP = MapGraph.load("map/normal.json")


def make_dispatcher() -> Dispatcher:
    return Dispatcher(f"fac-{uuid.uuid4().hex[:6]}",
                      map_graph=MapGraph.load("map/normal.json"))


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


def _patch_podman_json(monkeypatch, ps="[]", pod="[]", stats="[]"):
    """subprocess.run fake serving canned JSON per command kind (ps / pod /
    stats), plus a Popen fake recording the parallel removal commands."""
    calls = []
    pops = []

    def fake_run(cmd, **kwargs):
        calls.append(cmd)
        out = pod if "pod" in cmd else stats if "stats" in cmd else ps
        return type("R", (), {"returncode": 0, "stdout": out, "stderr": ""})()

    class FakeProc:
        def wait(self, timeout=None):
            return 0

        def kill(self):
            pass

    def fake_popen(cmd, **kwargs):
        pops.append(cmd)
        return FakeProc()

    monkeypatch.setattr("server.robots_factory.subprocess.run", fake_run)
    monkeypatch.setattr("server.robots_factory.subprocess.Popen", fake_popen)
    return calls, pops


def test_cleanup_removes_pods_in_parallel_but_spares_running_ones(monkeypatch):
    """Graceful exit: labelled containers are rm -f'd in parallel (3 s stop
    grace), infra stays (dies with its pod). An infra-only pod still reports
    Running, so it is judged by its container count; the server's own pod
    (server + infra = 2) survives."""
    calls, pops = _patch_podman_json(monkeypatch,
        ps=json.dumps([{"Id": "aaa", "Names": ["rob-1"], "IsInfra": False},
                       {"Id": "bbb", "Names": ["x-infra"], "IsInfra": True}]),
        pod=json.dumps([
            {"Name": "rob-pod", "Status": "Running", "Containers": ["bbb"]},
            {"Name": "stopped-pod", "Status": "Exited", "Containers": ["i1", "i2"]},
            {"Name": "j_okey-dispatch", "Status": "Running",
             "Containers": ["srv", "i3"]}]))
    PodmanRobotFactory.cleanup()
    assert ["podman", "rm", "-f", "-t", "3", "aaa"] in pops  # one process each
    assert ["podman", "pod", "rm", "-f", "-t", "3", "rob-pod"] in pops
    assert ["podman", "pod", "rm", "-f", "-t", "3", "stopped-pod"] in pops
    assert not any("j_okey-dispatch" in c for c in pops)
    assert not any("bbb" in c for c in pops)  # infra not rm'd directly
    # containers go first; the pod sweep judges the aftermath
    assert pops[0][1] == "rm" and calls[-1][1] == "pod"


def test_cleanup_noop_without_pods(monkeypatch):
    calls, pops = _patch_podman_json(monkeypatch)
    PodmanRobotFactory.cleanup()
    assert calls == [["podman", "ps", "-a", "--filter", "label=j_okey=1",
                      "--format", "json"],
                     ["podman", "pod", "ps", "--filter", "label=j_okey=1",
                      "--format", "json"]]
    assert pops == []


def test_stats_reports_free_cpu_ram_and_uptime(monkeypatch):
    now = time.time()
    calls, _pops = _patch_podman_json(monkeypatch,
        ps=json.dumps([  # running robot, exited robot, pod infra container
            {"Id": "a1", "Names": ["rob"], "IsInfra": False, "State": "running",
             "StartedAt": now - 3665, "ExitedAt": -62135596800},
            {"Id": "b2", "Names": ["dead"], "IsInfra": False, "State": "exited",
             "StartedAt": now - 7200, "ExitedAt": now - 90},
            {"Id": "c3", "Names": ["x-infra"], "IsInfra": True, "State": "running"},
        ]),
        stats=json.dumps([{"name": "rob", "cpu_percent": "12.5%",
                           "mem_percent": "62.5%"}]))
    rows = {r["pod"]: r for r in PodmanRobotFactory.stats()}
    rob = rows["rob"]
    assert (rob["cpuFreePct"], rob["ramFreePct"], rob["running"]) == (87.5, 37.5, True)
    assert rob["uptime"].startswith("1h 01m")
    assert rows["dead"]["running"] is False
    assert rows["dead"]["cpuFreePct"] is None  # no stats for a down pod
    assert rows["dead"]["uptime"].startswith("0h 01m")  # downtime since exit
    stats_cmd = next(c for c in calls if "stats" in c)
    assert "rob" in stats_cmd and "dead" not in stats_cmd  # only running pods
