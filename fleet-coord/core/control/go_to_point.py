"""Go-to-point controller for a holonomic (mecanum) robot.

Pure Python, no hardware imports: the same controller runs on the real
robots (pose from the camera) and later in the simulator.

Design notes for the Smorphi:
  - Holonomic, so translation and heading are controlled separately: the
    robot slides straight to the goal while turning toward the goal heading.
  - The motors are open-loop and have a PWM dead zone: very small commands
    don't move the robot at all. So the speed command has a floor (v_min)
    while outside the goal tolerance, instead of shrinking to zero.
  - Camera latency (phone stream ~0.1-0.2 s) limits how high the gains can
    go before the robot overshoots and oscillates. Defaults are conservative.
  - Hysteresis: once at the goal it stays "arrived" until pushed more than
    restart_factor x tolerance away, so camera noise doesn't make it twitch.
"""

from __future__ import annotations

import math
from dataclasses import dataclass


def wrap_angle(a: float) -> float:
    return math.atan2(math.sin(a), math.cos(a))


def world_to_body(vx: float, vy: float, theta: float) -> tuple[float, float]:
    """World-frame velocity -> robot body frame (forward, left)."""
    c, s = math.cos(theta), math.sin(theta)
    return c * vx + s * vy, -s * vx + c * vy


@dataclass
class GoToPointParams:
    kp_lin: float = 1.2         # 1/s: speed = kp_lin * distance (before limits)
    v_max: float = 0.15         # m/s
    v_min: float = 0.04         # m/s, floor to overcome the motor dead zone
    pos_tol: float = 0.03       # m
    kp_ang: float = 1.5         # 1/s
    w_max: float = 0.8          # rad/s
    w_min: float = 0.35         # rad/s, rotation dead zone floor
    ang_tol: float = math.radians(5)
    restart_factor: float = 2.0
    slow_radius: float = 0.15   # m, cap speed near the goal to avoid overshoot
    slow_v_max: float = 0.07    # m/s inside slow_radius


@dataclass
class Command:
    vx: float   # body frame, m/s forward
    vy: float   # body frame, m/s left
    w: float    # rad/s CCW
    arrived: bool
    distance: float
    heading_error: float


class GoToPoint:
    def __init__(self, params: GoToPointParams | None = None):
        self.p = params or GoToPointParams()
        self._arrived = False

    def reset(self) -> None:
        self._arrived = False

    def step(self, x: float, y: float, theta: float,
             tx: float, ty: float, ttheta: float | None = None) -> Command:
        """One control step. ttheta=None means 'keep current heading'."""
        p = self.p
        ex, ey = tx - x, ty - y
        d = math.hypot(ex, ey)
        eth = 0.0 if ttheta is None else wrap_angle(ttheta - theta)

        # Arrival with hysteresis.
        if self._arrived:
            if d > p.restart_factor * p.pos_tol or abs(eth) > p.restart_factor * p.ang_tol:
                self._arrived = False
        elif d <= p.pos_tol and abs(eth) <= p.ang_tol:
            self._arrived = True
        if self._arrived:
            return Command(0.0, 0.0, 0.0, True, d, eth)

        # Translation.
        if d > p.pos_tol:
            vmax = p.slow_v_max if d < p.slow_radius else p.v_max
            speed = min(max(p.kp_lin * d, p.v_min), vmax)
            vwx, vwy = ex / d * speed, ey / d * speed
        else:
            vwx = vwy = 0.0

        # Heading.
        if abs(eth) > p.ang_tol:
            w = p.kp_ang * eth
            w = math.copysign(min(max(abs(w), p.w_min), p.w_max), w)
        else:
            w = 0.0

        # The robot commands are in its own frame, so rotate the world-frame
        # velocity by the current heading.
        bvx, bvy = world_to_body(vwx, vwy, theta)
        return Command(bvx, bvy, w, False, d, eth)
