"""LinkFlapper tests: the flap lifecycle against a fake podman/iptables
runner — no real podman, no root, nothing timing-fragile."""
import time

import pytest

import server.link_flapper as lf
from server.link_flapper import LinkFlapper
from tests.test_dispatcher import add_robot, make_dispatcher


@pytest.fixture
def dispatcher_setup():
    d = make_dispatcher()
    add_robot(d, "r1", "n22")
    return d


@pytest.fixture(autouse=True)
def fast_flap(monkeypatch):
    """Window/period small enough to see a full cycle in a test."""
    monkeypatch.setattr(lf, "WINDOW", 0.05)
    monkeypatch.setattr(lf, "PERIOD", 0.12)
    lf._flaps.clear()
    lf._ips.clear()
    yield
    LinkFlapper.stop_all()


@pytest.fixture
def commands(monkeypatch):
    recorded: list[list[str]] = []

    def fake_run(cmd):
        recorded.append(cmd)
        return "10.0.0.42\n" if "inspect" in cmd else ""  # any pod IP

    monkeypatch.setattr(lf, "_run", fake_run)
    return recorded


def _iptables(recorded, install):
    flag = "-I" if install else "-D"
    return [c for c in recorded if "iptables" in c and flag in c]


def test_toggle_flaps_and_stops(dispatcher_setup, commands):
    d = dispatcher_setup
    LinkFlapper(d).toggle("r1", True)
    assert d.map.robots["r1"].unstable is True
    deadline = time.monotonic() + 5
    while time.monotonic() < deadline and not _iptables(commands, True):
        time.sleep(0.01)
    assert _iptables(commands, True), "reject rule never installed"
    assert any("10.0.0.42/32" in c for c in _iptables(commands, True))
    LinkFlapper.stop("r1")
    assert _iptables(commands, False), "reject rule never removed"
    assert "r1" not in lf._flaps


def test_toggle_off_without_prior_on_is_a_noop(dispatcher_setup, commands):
    LinkFlapper(dispatcher_setup).toggle("r1", False)
    assert "r1" not in lf._flaps
    assert not [c for c in commands if "iptables" in c]


def test_toggle_unknown_robot(dispatcher_setup, commands):
    with pytest.raises(ValueError, match="no such robot"):
        LinkFlapper(dispatcher_setup).toggle("ghost", True)


def test_stop_all_retires_every_flapper(dispatcher_setup, commands):
    d = dispatcher_setup
    add_robot(d, "r2", "n23")
    LinkFlapper(d).toggle("r1", True)
    LinkFlapper(d).toggle("r2", True)
    assert set(lf._flaps) == {"r1", "r2"}
    LinkFlapper.stop_all()
    assert lf._flaps == {}


def test_flap_thread_survives_podman_hiccups(dispatcher_setup, monkeypatch):
    def broken_run(cmd):
        raise RuntimeError("podman unreachable")

    monkeypatch.setattr(lf, "_run", broken_run)
    d = dispatcher_setup
    LinkFlapper(d).toggle("r1", True)  # must not raise
    time.sleep(0.15)  # a few broken cycles: the thread keeps looping
    LinkFlapper.stop("r1")  # joins cleanly: the thread never crashed
