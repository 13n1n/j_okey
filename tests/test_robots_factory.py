"""Factories: script-path resolution + destroy (mocked podman)."""
import pytest

from lib.models import MapGraph
from server.robots_factory import LocalRobotFactory, PodmanRobotFactory, _resolve_script
from server.dispatcher import Dispatcher
from server.transport import MemoryTransport

MAP = MapGraph.load("map/normal.json")


def make_dispatcher() -> Dispatcher:
    import uuid
    return Dispatcher(f"fac-{uuid.uuid4().hex[:6]}", MAP, MemoryTransport())


def test_explicit_script_wins(tmp_path):
    f = tmp_path / "spawn.sh"
    f.write_text("#!/bin/bash\ntrue\n")
    assert _resolve_script(str(f)) == str(f)


def test_repo_layout_fallback(monkeypatch):
    monkeypatch.delenv("SPAWN_SCRIPT", raising=False)
    assert _resolve_script(None).endswith("deploy/spawn_robot.sh")


def test_env_override(monkeypatch, tmp_path):
    f = tmp_path / "overridden.sh"
    f.write_text("#!/bin/bash\ntrue\n")
    monkeypatch.setenv("SPAWN_SCRIPT", str(f))
    assert _resolve_script(None) == str(f)


def test_missing_script_raises(monkeypatch, tmp_path):
    monkeypatch.delenv("SPAWN_SCRIPT", raising=False)
    monkeypatch.chdir(tmp_path)
    with pytest.raises(RuntimeError, match="spawn_robot.sh not found"):
        _resolve_script(None)


def test_robot_mqtt_host_override(monkeypatch, tmp_path):
    stub = tmp_path / "spawn.sh"
    captured = tmp_path / "env.txt"
    stub.write_text(f"#!/bin/bash\nenv | grep -E '^(MQTT_HOST|INIT)' > {captured}\n")
    monkeypatch.setenv("ROBOT_MQTT_HOST", "j_okey-dispatch")
    d = make_dispatcher()
    factory = PodmanRobotFactory(d, MAP, mqtt_host="mosquitto", script=str(stub))
    factory.create("rob", "n00")
    env = captured.read_text()
    assert "MQTT_HOST=j_okey-dispatch" in env
    assert "INIT_X=0.5" in env and "INIT_Y=4.5" in env


def test_podman_destroy_runs_pod_rm(monkeypatch):
    d = make_dispatcher()
    factory = PodmanRobotFactory(d, MAP, script="deploy/spawn_robot.sh")
    calls = []
    monkeypatch.setattr("server.robots_factory.subprocess.run",
                        lambda cmd, **k: calls.append(cmd) or type("R", (), {"returncode": 0})())
    d.register("rob", "n22")
    factory.destroy("rob")
    assert calls[-1][1:] == ["pod", "rm", "-f", "rob"] or calls[-1][-3:] == ["pod", "rm", "-f", "rob"]
    assert d.serials() == []  # record removed


def test_local_factory_create_and_destroy():
    d = make_dispatcher()
    f = LocalRobotFactory(d)
    f.create("r1", "n22")
    assert d.serials() == ["r1"]
    f.destroy("r1")
    assert d.serials() == []
    assert d.world.bodies == []
