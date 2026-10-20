"""Physical world: the simplest deterministic "gazebo replacement".

Non-holonomic body: it moves only forward/backward along its heading at a
commanded speed, and pivots at a constant 160 deg/s. Accelerations (linear
and angular) are infinite — commanded values take effect instantly.

Walls are solid, infinite-mass, on the map borders; contact is perfectly
inelastic: the normal velocity component is removed, the tangential one is
preserved (reprojected onto the heading) — robots slide along walls, never
bounce, never penetrate. Fixed timestep from the caller keeps it
deterministic.
"""
from __future__ import annotations

import math

from .models import Bounds

ROT_SPEED = math.radians(160.0)  # constant heading rate, deg/s -> rad/s
TICK = 1.0 / 30.0


def angle_diff(target: float, current: float) -> float:
    """Shortest signed rotation from `current` heading to `target`, in [-pi, pi]."""
    return (target - current + math.pi) % (2.0 * math.pi) - math.pi


class Body:
    def __init__(self, x: float, y: float, radius: float = 0.25):
        self.x = x
        self.y = y
        self.radius = radius
        self.heading = 0.0  # rad, 0 = +x (east)
        self.v = 0.0  # signed forward speed, m/s (+forward / -backward)
        self.desired_v = 0.0
        self.desired_heading = 0.0
        self.contacts: set[str] = set()  # walls touched during last step

    def command(self, v: float, heading: float) -> None:
        """Set the motion setpoint: speed along (a possibly new) heading."""
        self.desired_v = v
        self.desired_heading = heading

    @property
    def speed(self) -> float:
        return abs(self.v)

    @property
    def vx(self) -> float:
        return math.cos(self.heading) * self.v

    @property
    def vy(self) -> float:
        return math.sin(self.heading) * self.v


class PhysicalWorld:
    def __init__(self, bounds: Bounds):
        self.bounds = bounds
        self.bodies: list[Body] = []

    def add_body(self, body: Body) -> Body:
        self.bodies.append(body)
        return body

    def step(self, dt: float) -> None:
        for b in self.bodies:
            turn = angle_diff(b.desired_heading, b.heading)
            max_turn = ROT_SPEED * dt
            b.heading = (b.heading + max(-max_turn, min(max_turn, turn))) % (2.0 * math.pi)
            b.v = b.desired_v  # infinite linear acceleration
            vx, vy = b.vx, b.vy
            b.x += vx * dt
            b.y += vy * dt
            b.contacts.clear()
            self._walls(b, vx, vy)

    def _walls(self, b: Body, vx: float, vy: float) -> None:
        """Perfectly inelastic contact with infinite-mass border walls."""
        x0, y0, x1, y1 = self.bounds.x0, self.bounds.y0, self.bounds.x1, self.bounds.y1
        r = b.radius
        if b.x < x0 + r:
            b.x, vx, _ = x0 + r, (0.0 if vx < 0 else vx), b.contacts.add("west")
        if b.x > x1 - r:
            b.x, vx, _ = x1 - r, (0.0 if vx > 0 else vx), b.contacts.add("east")
        if b.y < y0 + r:
            b.y, vy, _ = y0 + r, (0.0 if vy < 0 else vy), b.contacts.add("south")
        if b.y > y1 - r:
            b.y, vy, _ = y1 - r, (0.0 if vy > 0 else vy), b.contacts.add("north")
        # tangential component only, reprojected onto the heading
        b.v = vx * math.cos(b.heading) + vy * math.sin(b.heading)
