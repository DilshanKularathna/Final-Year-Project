"""Drives several robots to targets using camera poses.

Hardware-side glue between poses (camera), the go-to-point controller (core)
and the UDP links (robots). Kept free of GUI code so it can be tested
against mock robots with fake poses.

Safety rules applied every step:
  - no fresh camera pose (tag lost > max_pose_age_s) -> robot gets zero velocity
  - robot outside the arena bounds -> zero velocity
  - two robots closer than min_separation_m -> a robot moving toward the
    other is stopped (a stopgap until the planner handles robot-robot
    conflicts properly)
The firmware watchdog adds a further layer: if this program stops sending,
every robot stops within 0.3 s.
"""

from __future__ import annotations

import csv
import math
import time
from dataclasses import dataclass, field
from pathlib import Path

from core.control.go_to_point import GoToPoint, GoToPointParams


@dataclass
class Target:
    x: float
    y: float
    theta: float | None = None


@dataclass
class RobotSlot:
    robot_id: int
    link: object                    # SmorphiLink or anything with send_velocity/stop
    controller: GoToPoint = field(default_factory=GoToPoint)
    target: Target | None = None
    status: str = "idle"            # idle | moving | arrived | lost | blocked | out_of_bounds
    blocked_by: int | None = None   # robot id, when status == "blocked"
    last_cmd: tuple = (0.0, 0.0, 0.0)


class FleetDriver:
    def __init__(self, links: dict[int, object], bounds,
                 params: GoToPointParams | None = None,
                 max_pose_age_s: float = 0.4, min_separation_m: float = 0.30,
                 log_path: str | Path | None = None):
        self.bounds = bounds
        self.max_pose_age_s = max_pose_age_s
        self.min_sep = min_separation_m
        self.slots = {rid: RobotSlot(rid, link, GoToPoint(params)) for rid, link in links.items()}
        self._log = None
        if log_path:
            Path(log_path).parent.mkdir(parents=True, exist_ok=True)
            self._log_f = open(log_path, "w", newline="")
            self._log = csv.writer(self._log_f)
            self._log.writerow(["t", "robot", "x", "y", "theta", "pose_age",
                                "tx", "ty", "ttheta", "vx", "vy", "w", "status", "dist"])

    def set_target(self, robot_id: int, x: float, y: float, theta: float | None = None) -> None:
        s = self.slots[robot_id]
        s.target = Target(x, y, theta)
        s.controller.reset()
        s.status = "moving"

    def clear_target(self, robot_id: int) -> None:
        s = self.slots[robot_id]
        s.target = None
        s.status = "idle"
        s.link.stop()

    def stop_all(self) -> None:
        for rid in self.slots:
            self.clear_target(rid)

    def _inside(self, x, y):
        x0, x1, y0, y1 = self.bounds
        return x0 <= x <= x1 and y0 <= y <= y1

    def step(self, poses: dict, now: float) -> None:
        """poses: {robot_id: object with x, y, theta, t}. Call at ~20 Hz."""
        planned = {}
        for rid, s in self.slots.items():
            s.blocked_by = None
            p = poses.get(rid)
            fresh = p is not None and now - p.t <= self.max_pose_age_s
            if s.target is None:
                planned[rid] = (0.0, 0.0, 0.0, None)
                continue
            if not fresh:
                s.status = "lost"
                planned[rid] = (0.0, 0.0, 0.0, None)
                continue
            if not self._inside(p.x, p.y):
                s.status = "out_of_bounds"
                planned[rid] = (0.0, 0.0, 0.0, None)
                continue
            cmd = s.controller.step(p.x, p.y, p.theta, s.target.x, s.target.y, s.target.theta)
            s.status = "arrived" if cmd.arrived else "moving"
            planned[rid] = (cmd.vx, cmd.vy, cmd.w, cmd.distance)

        # Robot-robot proximity guard (world frame).
        for rid, (vx, vy, w, d) in list(planned.items()):
            p = poses.get(rid)
            if p is None or (vx == 0 and vy == 0):
                continue
            c, s_ = math.cos(p.theta), math.sin(p.theta)
            vwx, vwy = c * vx - s_ * vy, s_ * vx + c * vy
            for oid, op in poses.items():
                if oid == rid or op is None or now - op.t > self.max_pose_age_s:
                    continue
                dx, dy = op.x - p.x, op.y - p.y
                if math.hypot(dx, dy) < self.min_sep and vwx * dx + vwy * dy > 0:
                    planned[rid] = (0.0, 0.0, w, d)
                    self.slots[rid].status = "blocked"
                    self.slots[rid].blocked_by = oid
                    break

        for rid, (vx, vy, w, d) in planned.items():
            s = self.slots[rid]
            if s.target is not None:
                s.link.send_velocity(vx, vy, w)
            s.last_cmd = (vx, vy, w)
            if self._log is not None:
                p = poses.get(rid)
                tg = s.target
                self._log.writerow([
                    f"{now:.3f}", rid,
                    *(("", "", "", "") if p is None else
                      (f"{p.x:.4f}", f"{p.y:.4f}", f"{p.theta:.4f}", f"{now - p.t:.3f}")),
                    *(("", "", "") if tg is None else
                      (f"{tg.x:.4f}", f"{tg.y:.4f}", "" if tg.theta is None else f"{tg.theta:.4f}")),
                    f"{vx:.4f}", f"{vy:.4f}", f"{w:.4f}", s.status,
                    "" if d is None else f"{d:.4f}",
                ])

    def close(self) -> None:
        for s in self.slots.values():
            try:
                s.link.stop()
            except OSError:
                pass
        if self._log is not None:
            self._log_f.close()


def default_log_path(root: Path) -> Path:
    return root / "logs" / f"go_to_point_{time.strftime('%Y%m%d_%H%M%S')}.csv"
