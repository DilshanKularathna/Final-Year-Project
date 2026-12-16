"""Simulator/robot boundary contracts; implementations stay outside core math."""

from dataclasses import dataclass
from typing import Iterable, Protocol

from .fusion import Detection


@dataclass(frozen=True)
class Pose:
    x: float
    y: float
    heading: float
    timestamp: float


class PoseProvider(Protocol):
    def pose_at(self, timestamp: float) -> Pose: ...


class DetectionSource(Protocol):
    def detections(self) -> Iterable[Detection]: ...


class MapClient(Protocol):
    @property
    def map_timestamp(self) -> float: ...

    def receive_map(self, risk: object, keepout: object, timestamp: float) -> None: ...


class Controller(Protocol):
    def command_velocity(self, vx: float, vy: float, omega: float = 0.0) -> None: ...


class ObservationTaskAssigner(Protocol):
    """Future task interface for risk/staleness/uncertainty sensing value."""

    def value_of_observing(self, cell: tuple[int, int]) -> float: ...

    def assign_observation_task(self, cell: tuple[int, int], value: float) -> None: ...

