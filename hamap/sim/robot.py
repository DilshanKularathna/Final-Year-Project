"""Acceleration-limited holonomic robot and nearest-free-robot task assigner."""

from dataclasses import dataclass, field
import math

import numpy as np

from hamap.core.planner import astar
from .world import Warehouse


@dataclass
class Task:
    pickup: tuple[int, int]
    goal: tuple[int, int]
    phase: str = "pickup"
    shortest_distance_m: float = 0.0
    start_distance_m: float = 0.0


@dataclass
class Robot:
    robot_id: int
    x: float
    y: float
    heading: float = 0.0
    vx: float = 0.0
    vy: float = 0.0
    max_speed: float = 1.0
    max_acceleration: float = 1.0
    path: list[tuple[int, int]] = field(default_factory=list)
    path_index: int = 0
    task: Task | None = None
    distance_m: float = 0.0

    @property
    def idle(self) -> bool:
        return self.task is None

    def plan(self, world: Warehouse, risk: np.ndarray, weight: float = 0.0,
             keepout: np.ndarray | None = None, target: tuple[int, int] | None = None) -> float:
        if target is None:
            if self.task is None:
                return 0.0
            target = self.task.pickup if self.task.phase == "pickup" else self.task.goal
        start = world.grid.world_to_cell(self.x, self.y)
        self.path, cost = astar(world.free, risk, start, target,
                                world.grid.cell_size, weight, keepout)
        self.path_index = min(1, max(0, len(self.path) - 1))
        return cost

    def update(self, world: Warehouse, dt: float, humans: list[tuple[float, float]],
               speed_factor: float = 1.0) -> None:
        desired = np.zeros(2)
        target = None
        while self.path_index < len(self.path):
            target = np.asarray(world.grid.cell_center(*self.path[self.path_index]))
            pos = np.asarray((self.x, self.y))
            delta = target - pos
            if np.linalg.norm(delta) < 0.12:
                self.path_index += 1
                continue
            desired = delta / max(float(np.linalg.norm(delta)), 1e-9) * self.max_speed * speed_factor
            break
        # Local collision avoidance against nearby people.
        pos = np.asarray((self.x, self.y))
        for hx, hy in humans:
            away = pos - np.asarray((hx, hy))
            dist = float(np.linalg.norm(away))
            if dist < 1.0:
                desired[:] = 0.0
                break
        dv = desired - np.asarray((self.vx, self.vy))
        max_change = self.max_acceleration * dt
        norm = float(np.linalg.norm(dv))
        if norm > max_change:
            dv *= max_change / norm
        self.vx += float(dv[0])
        self.vy += float(dv[1])
        velocity = np.asarray((self.vx, self.vy))
        speed = float(np.linalg.norm(velocity))
        limit = self.max_speed * speed_factor
        if speed > limit > 0:
            velocity *= limit / speed
            self.vx, self.vy = map(float, velocity)
        nx, ny = self.x + self.vx * dt, self.y + self.vy * dt
        try:
            row, col = world.grid.world_to_cell(nx, ny)
            if world.free[row, col]:
                step = math.hypot(nx - self.x, ny - self.y)
                self.x, self.y = nx, ny
                self.distance_m += step
                if speed > 1e-5:
                    self.heading = math.atan2(self.vy, self.vx)
            else:
                self.vx = self.vy = 0.0
        except IndexError:
            self.vx = self.vy = 0.0


def assign_nearest_task(robots: list[Robot], world: Warehouse, task: Task) -> Robot | None:
    """Assign one task to the nearest idle robot, or leave it queued by caller."""
    idle = [r for r in robots if r.idle]
    if not idle:
        return None
    robot = min(idle, key=lambda r: math.hypot(r.x - world.grid.cell_center(*task.pickup)[0],
                                              r.y - world.grid.cell_center(*task.pickup)[1]))
    robot.task = task
    robot.plan(world, np.zeros(world.grid.shape), target=task.pickup)
    return robot

