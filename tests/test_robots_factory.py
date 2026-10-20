"""PodmanRobotFactory script-path resolution (the /api/robots 500 regression)."""
import pytest

from server.robots_factory import PodmanRobotFactory, _resolve_script
from sim.models import MapGraph

MAP = MapGraph.load("map/normal.json")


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
    monkeypatch.chdir(tmp_path)  # no deploy/ here, and /app/spawn_robot.sh absent on host
    with pytest.raises(RuntimeError, match="spawn_robot.sh not found"):
        _resolve_script(None)


def test_factory_resolves_in_repo():
    factory = PodmanRobotFactory(MAP)
    assert factory.script.endswith("spawn_robot.sh")


def test_robot_mqtt_host_override(monkeypatch, tmp_path):
    """Robots in other pods must get ROBOT_MQTT_HOST (pod name), not the
    in-pod broker alias (the /api/robots crash-loop regression)."""
    stub = tmp_path / "spawn.sh"
    captured = tmp_path / "env.txt"
    stub.write_text(f"#!/bin/bash\nenv | grep -E '^(MQTT_HOST|INIT)' > {captured}\n")
    monkeypatch.setenv("ROBOT_MQTT_HOST", "j_okey-dispatch")
    factory = PodmanRobotFactory(MAP, mqtt_host="mosquitto", script=str(stub))
    factory.create("rob", "n00")
    env = captured.read_text()
    assert "MQTT_HOST=j_okey-dispatch" in env
    assert "INIT_X=0.5" in env and "INIT_Y=4.5" in env
