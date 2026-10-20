import math

import pytest

from sim.models import Bounds
from sim.world import ROT_SPEED, TICK, Body, PhysicalWorld, angle_diff


def run(world, seconds):
    for _ in range(int(round(seconds / TICK))):
        world.step(TICK)


def run_steps(world, n):
    for _ in range(n):
        world.step(TICK)


def test_forward_constant_speed():
    w = PhysicalWorld(Bounds(x0=0, y0=0, x1=10, y1=10))
    b = w.add_body(Body(5, 5))
    b.command(1.5, 0.0)
    run(w, 1.0)
    assert b.x == pytest.approx(5 + 1.5, abs=0.02)
    assert b.y == pytest.approx(5.0)
    assert b.v == 1.5


def test_backward_primitive_exists():
    w = PhysicalWorld(Bounds(x0=0, y0=0, x1=10, y1=10))
    b = w.add_body(Body(5, 5))
    b.command(-1.5, 0.0)
    run(w, 1.0)
    assert b.x == pytest.approx(5 - 1.5, abs=0.02)
    assert b.v == -1.5


def test_instant_accel_and_stop():
    w = PhysicalWorld(Bounds(x0=0, y0=0, x1=10, y1=10))
    b = w.add_body(Body(5, 5))
    b.command(1.5, 0.0)
    w.step(TICK)
    assert b.v == 1.5  # reached full speed in one tick
    b.command(0.0, 0.0)
    w.step(TICK)
    assert b.v == 0.0  # and stops instantly


def test_rotation_rate_limited():
    w = PhysicalWorld(Bounds(x0=0, y0=0, x1=10, y1=10))
    b = w.add_body(Body(5, 5))
    b.command(0.0, math.pi / 2)
    run_steps(w, 7)  # 7 ticks = 0.2333 s = 37.3 deg at 160 deg/s
    assert b.heading == pytest.approx(math.radians(7 * 160.0 / 30.0))  # exactly rate-limited
    assert b.speed == 0.0  # pivoting, not drifting
    run(w, 0.5)  # total > 0.5625 s needed for 90 deg
    assert abs(angle_diff(math.pi / 2, b.heading)) < math.radians(0.5)
    assert b.heading <= math.pi / 2 + 1e-9  # no overshoot


def test_shortest_way_around():
    w = PhysicalWorld(Bounds(x0=0, y0=0, x1=10, y1=10))
    b = w.add_body(Body(5, 5))
    b.command(0.0, math.pi - 0.1)  # +174 deg is shorter than -186 deg
    run(w, 0.2)  # 0.2 s at 160 deg/s = 32 deg
    assert math.radians(30) < b.heading < math.radians(35)  # turned CCW, no wrap trip
    run(w, 1.2)
    assert abs(angle_diff(math.pi - 0.1, b.heading)) < math.radians(0.5)


def test_inelastic_wall_stop_facing():
    w = PhysicalWorld(Bounds(x0=0, y0=0, x1=2, y1=2))
    b = w.add_body(Body(1.0, 1.0))
    b.command(1.5, 0.0)  # straight into the east wall
    run(w, 1.0)
    assert b.x == pytest.approx(2 - b.radius)  # clamped, never penetrates
    assert b.v == 0.0  # facing the wall: nothing tangential remains
    assert "east" in b.contacts


def test_wall_slide_keeps_tangential():
    w = PhysicalWorld(Bounds(x0=0, y0=0, x1=2, y1=10))  # tall: only east wall hit
    r = Body(0, 0).radius
    b = w.add_body(Body(2 - r - 0.05, 1.0))
    b.command(0.0, math.pi / 4)
    run(w, 0.2)  # pre-align the 45 deg heading in place
    b.command(1.5, math.pi / 4)  # diagonal into the east wall
    y_at_contact = b.y
    run(w, 1.0)
    assert b.x == pytest.approx(2 - r)
    assert "east" in b.contacts
    slid = b.y - y_at_contact
    assert slid == pytest.approx(1.5 * math.sin(math.pi / 4) * 0.95, rel=0.05)  # slides at tangential rate
    assert 0.0 < b.v < 1.5  # normal removed, tangential kept (reprojected on heading)


def test_all_four_walls():
    w = PhysicalWorld(Bounds(x0=0, y0=0, x1=2, y1=2))
    for heading, contact in ((0.0, "east"), (math.pi, "west"),
                             (math.pi / 2, "north"), (-math.pi / 2, "south")):
        b = w.add_body(Body(1, 1))
        b.command(0.0, heading)
        run(w, 1.3)  # align first (up to 180 deg = 1.125 s), no drift while pivoting
        b.command(1.5, heading)
        run(w, 0.5)
        assert contact in b.contacts


def test_determinism():
    def run_fresh():
        w = PhysicalWorld(Bounds(x0=0, y0=0, x1=2, y1=2))
        b = w.add_body(Body(1, 1))
        b.command(0.0, math.pi / 3)
        w.step(TICK)
        b.command(1.5, math.pi / 3)
        run(w, 2.0)
        return (round(b.x, 9), round(b.y, 9), round(b.heading, 9), round(b.v, 9))

    assert run_fresh() == run_fresh()
