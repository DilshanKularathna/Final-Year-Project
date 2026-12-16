"""Schedule-driven waypoint humans with simple pedestrian separation."""

from dataclasses import dataclass
import math

import numpy as np

from hamap.core.planner import astar
from .schedule import Schedule
from .world import Warehouse


@dataclass
class Human:
    x: float
    y: float
    target: tuple[int, int]
    speed: float
    active: bool = True
    pause: float = 0.0
    path: list[tuple[int, int]] | None = None
    path_index: int = 0


class HumanPopulation:
    def __init__(self, world: Warehouse, rng: np.random.Generator,
                 schedule: Schedule | None = None, max_people: int = 5):
        self.world, self.rng = world, rng
        self.schedule = schedule or Schedule()
        self.max_people = max_people
        cells = np.argwhere(world.free)
        self.humans = []
        self.zones = [world.packing, world.dock, world.charging]
        self.cells = cells

    def update(self, timestamp: float, dt: float, behavior_change: bool = False) -> None:
        count = min(self.max_people, self.schedule.active_people(timestamp, behavior_change))
        while len(self.humans) < count:
            row, col = self.cells[int(self.rng.integers(len(self.cells)))]
            x, y = self.world.grid.cell_center(int(row), int(col))
            self.humans.append(Human(x, y, (int(row), int(col)),
                                     float(self.rng.uniform(0.8, 1.5))))
        for idx, human in enumerate(self.humans):
            human.active = idx < count
            if not human.active:
                continue
            if human.pause > 0:
                human.pause = max(0.0, human.pause - dt)
                continue
            if self.rng.random() < 0.002:
                human.pause = float(self.rng.uniform(1.0, 8.0))
                continue
            zone = self.zones[int(self.rng.integers(len(self.zones)))]
            if not zone:
                continue
            if math.hypot(*[a - b for a, b in zip(
                    self.world.grid.cell_center(*human.target), (human.x, human.y))]) < 0.2:
                human.target = zone[int(self.rng.integers(len(zone)))]
                start = self.world.grid.world_to_cell(human.x, human.y)
                human.path, _ = astar(self.world.free, np.zeros(self.world.grid.shape),
                                      start, human.target, self.world.grid.cell_size, 0.0)
                human.path_index = min(1, max(0, len(human.path) - 1))
            if not human.path:
                start = self.world.grid.world_to_cell(human.x, human.y)
                human.path, _ = astar(self.world.free, np.zeros(self.world.grid.shape),
                                      start, human.target, self.world.grid.cell_size, 0.0)
                human.path_index = min(1, max(0, len(human.path) - 1))
            while human.path_index < len(human.path):
                tx, ty = self.world.grid.cell_center(*human.path[human.path_index])
                if math.hypot(tx - human.x, ty - human.y) >= 0.08:
                    break
                human.path_index += 1
            if human.path_index >= len(human.path):
                continue
            tx, ty = self.world.grid.cell_center(*human.path[human.path_index])
            dx, dy = tx - human.x, ty - human.y
            dist = math.hypot(dx, dy)
            if dist < 0.05:
                continue
            vx, vy = dx / dist, dy / dist
            for other in self.humans:
                if other is human or not other.active:
                    continue
                ox, oy = human.x - other.x, human.y - other.y
                sep = math.hypot(ox, oy)
                if 1e-6 < sep < 0.7:
                    vx += ox / sep * (0.7 - sep)
                    vy += oy / sep * (0.7 - sep)
            norm = math.hypot(vx, vy) or 1.0
            nx = human.x + vx / norm * human.speed * dt
            ny = human.y + vy / norm * human.speed * dt
            try:
                self.world.grid.world_to_cell(nx, ny)
                human.x, human.y = nx, ny
            except IndexError:
                human.target = tuple(map(int, self.cells[int(self.rng.integers(len(self.cells)))]))

    def positions(self) -> list[tuple[float, float]]:
        return [(h.x, h.y) for h in self.humans if h.active]

