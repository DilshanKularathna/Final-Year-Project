"""Configurable grid-ray sensor model for a planar warehouse."""

from dataclasses import dataclass
import math

import numpy as np

from hamap.core.fusion import Detection
from .humans import HumanPopulation
from .world import Warehouse


@dataclass(frozen=True)
class SensorConfig:
    range_m: float = 5.0
    fov_deg: float = 180.0
    mounting_yaw: float = 0.0
    detection_probability: float = 0.95
    position_noise_m: float = 0.05
    false_positive_rate_hz: float = 0.0
    confidence_min: float = 0.5
    frame_rate: float = 10.0

    def __post_init__(self) -> None:
        if (self.range_m <= 0 or not 0 < self.fov_deg <= 360 or
                not 0 <= self.detection_probability <= 1 or
                self.position_noise_m < 0 or self.false_positive_rate_hz < 0 or
                not 0 <= self.confidence_min <= 1 or self.frame_rate <= 0):
            raise ValueError("invalid sensor parameter")


def _bresenham(a: tuple[int, int], b: tuple[int, int]):
    r0, c0 = a
    r1, c1 = b
    dr, dc = abs(r1 - r0), abs(c1 - c0)
    sr, sc = (1 if r0 < r1 else -1), (1 if c0 < c1 else -1)
    err = dc - dr
    while True:
        yield r0, c0
        if (r0, c0) == (r1, c1):
            break
        e2 = 2 * err
        if e2 > -dr:
            err -= dr
            c0 += sc
        if e2 < dc:
            err += dc
            r0 += sr


class Sensor:
    def __init__(self, world: Warehouse, config: SensorConfig = SensorConfig()):
        self.world, self.config = world, config

    def footprint(self, x: float, y: float, heading: float) -> np.ndarray:
        result = np.zeros(self.world.grid.shape, bool)
        try:
            start = self.world.grid.world_to_cell(x, y)
        except IndexError:
            return result
        for row in range(self.world.grid.rows):
            for col in range(self.world.grid.cols):
                if not self.world.free[row, col]:
                    continue
                tx, ty = self.world.grid.cell_center(row, col)
                dx, dy = tx - x, ty - y
                distance = math.hypot(dx, dy)
                if distance > self.config.range_m:
                    continue
                angle = math.atan2(dy, dx)
                offset = (angle - heading - self.config.mounting_yaw + math.pi) % (2 * math.pi) - math.pi
                if abs(offset) > math.radians(self.config.fov_deg) / 2:
                    continue
                line = list(_bresenham(start, (row, col)))
                if any(not self.world.free[r, c] for r, c in line[1:-1]):
                    continue
                result[row, col] = True
        return result

    def sense(self, robot_id: int, x: float, y: float, heading: float,
              humans: HumanPopulation, timestamp: float,
              rng: np.random.Generator) -> tuple[np.ndarray, list[Detection]]:
        visible = self.footprint(x, y, heading)
        detections = []
        for local_id, human in enumerate(humans.humans):
            if not human.active:
                continue
            try:
                cell = self.world.grid.world_to_cell(human.x, human.y)
            except IndexError:
                continue
            distance = math.hypot(human.x - x, human.y - y)
            if visible[cell] and distance <= self.config.range_m and rng.random() <= self.config.detection_probability:
                nx, ny = rng.normal(0, self.config.position_noise_m, size=2)
                detections.append(Detection(human.x + float(nx), human.y + float(ny),
                                            timestamp, 0.9, robot_id,
                                            math.atan2(human.y - y, human.x - x), human.speed,
                                            local_id))
        if rng.random() < self.config.false_positive_rate_hz / max(self.config.frame_rate, 1e-9):
            candidates = np.argwhere(visible)
            if len(candidates):
                row, col = candidates[int(rng.integers(len(candidates)))]
                fx, fy = self.world.grid.cell_center(int(row), int(col))
                detections.append(Detection(fx, fy, timestamp, 0.6, robot_id))
        return visible, detections

