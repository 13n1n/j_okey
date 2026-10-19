import time

from common.procstats import sample_process
from gui import state as gs


def test_sample_process_shape():
    s = sample_process()
    assert set(s) == {"cpu_pct", "mem_mb", "uptime_s"}
    assert s["mem_mb"] > 1
    assert s["uptime_s"] >= 0


def test_limits_for():
    assert gs.limits_for("sleepy-teapot-42-sim") == gs.ROBOT_LIMIT
    assert gs.limits_for("sleepy-teapot-42-bridge") == gs.ROBOT_LIMIT
    assert gs.limits_for("orchestrator") == "unlimited"
    assert gs.limits_for("gui") == "unlimited"
    assert gs.limits_for("mosquitto") == "unlimited"


def test_uptime_seconds_parses_rfc3339():
    import datetime
    now = time.time()
    started = "2026-10-19T12:00:00Z"
    ts = datetime.datetime.fromisoformat(started.replace("Z", "+00:00")).timestamp()
    assert gs.uptime_seconds(started, now) == int(now - ts)
    assert gs.uptime_seconds(None, now) is None
    assert gs.uptime_seconds("garbage", now) is None


def test_uptime_seconds_unix_int():
    now = 1_000_000.0
    assert gs.uptime_seconds(999_000, now) == 1000
    assert gs.uptime_seconds(1_000_500, now) == 0  # clock skew clamped


PODMAN_PS = [
    {"Id": "abc123", "Names": ["sleepy-teapot-42-sim"], "Image": "localhost/j_okey/ros:jazzy",
     "State": "Running", "Status": "Up 2 minutes", "Pod": "sleepy-teapot-42",
     "StartedAt": "2026-10-19T12:00:00Z"},
    {"Id": "def456", "Names": ["orchestrator"], "Image": "localhost/j_okey/dispatch:latest",
     "State": "Exited", "Status": "Exited (1)", "Pod": "j_okey-dispatch",
     "StartedAt": "2026-10-19T11:00:00Z"},
    {"Id": "aaa", "Names": "mosquitto", "Image": "docker.io/eclipse-mosquitto:2",
     "State": "Running", "Status": "Up 3 minutes", "Pod": "", "StartedAt": None},
    {"Id": "bbb", "Names": ["abc123-infra"], "Image": "localhost/podman-pause:latest",
     "State": "Running", "Status": "Up 3 minutes", "Pod": "sleepy-teapot-42",
     "StartedAt": None},
]


def test_normalize_containers():
    rows = gs.normalize_containers(PODMAN_PS)
    assert [r["name"] for r in rows] == ["sleepy-teapot-42-sim", "orchestrator", "mosquitto"]
    assert rows[0]["pod"] == "sleepy-teapot-42"
    assert rows[2]["pod"] == ""


def test_pod_name_map():
    pods = [{"Id": "sleepy-teapot-42", "Name": "sleepy-teapot-42", "Status": "Running"},
            {"Id": "hash1", "Name": "j_okey-dispatch", "Status": "Running"}]
    m = gs.pod_name_map(pods)
    assert m == {"sleepy-teapot-42": "sleepy-teapot-42", "hash1": "j_okey-dispatch"}


def test_system_rows_join_and_sort():
    containers = gs.normalize_containers(PODMAN_PS)
    telemetry = {
        "sleepy-teapot-42-sim": {"cpu_pct": 12.5, "mem_mb": 40.2, "uptime_s": 120},
        "orchestrator": {"cpu_pct": 3.0, "mem_mb": 61.0, "uptime_s": 999999},
    }
    rows = gs.system_rows(containers, telemetry, now=1_800_000_000.0)
    # sorted by (pod, name): "" (no pod) first, then dispatch, then robot pods
    assert [r["name"] for r in rows] == ["mosquitto", "orchestrator", "sleepy-teapot-42-sim"]
    orch = rows[1]
    assert orch["pod"] == "j_okey-dispatch"
    assert orch["cpu_pct"] == 3.0
    assert orch["limits"] == "unlimited"
    sim = next(r for r in rows if r["name"].endswith("-sim"))
    assert sim["cpu_pct"] == 12.5 and sim["limits"] == gs.ROBOT_LIMIT
    mq = next(r for r in rows if r["name"] == "mosquitto")
    assert mq["cpu_pct"] is None and mq["mem_mb"] is None
    assert mq["uptime_s"] is None  # StartedAt None and no telemetry fallback


def test_system_rows_uptime_fallback_to_telemetry():
    containers = gs.normalize_containers([PODMAN_PS[2]])  # StartedAt None
    telemetry = {"mosquitto": {"cpu_pct": 1.0, "mem_mb": 8.0, "uptime_s": 444}}
    rows = gs.system_rows(containers, telemetry, now=0)
    assert rows[0]["uptime_s"] == 444
