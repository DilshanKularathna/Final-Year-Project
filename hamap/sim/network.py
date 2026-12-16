"""Deterministic latency, packet-loss, clock-offset, and map-age emulation."""

from dataclasses import dataclass
import heapq
from typing import Any

import numpy as np


@dataclass
class Packet:
    delivery_time: float
    sequence: int
    robot_id: int
    capture_time: float
    payload: Any


class Network:
    def __init__(self, robot_count: int, rng: np.random.Generator,
                 latency_s: float = 0.0, packet_loss: float = 0.0,
                 clock_offsets_s: list[float] | None = None):
        self.rng = rng
        self.latency_s = max(0.0, latency_s)
        self.packet_loss = min(1.0, max(0.0, packet_loss))
        self.offsets = clock_offsets_s or [0.0] * robot_count
        self._queue: list[tuple[float, int, Packet]] = []
        self._seq = 0

    def send(self, robot_id: int, timestamp: float, payload: Any) -> None:
        if self.rng.random() < self.packet_loss:
            return
        packet = Packet(timestamp + self.latency_s, self._seq, robot_id,
                        timestamp + self.offsets[robot_id], payload)
        self._seq += 1
        heapq.heappush(self._queue, (packet.delivery_time, packet.sequence, packet))

    def receive_ready(self, now: float) -> list[Packet]:
        result = []
        while self._queue and self._queue[0][0] <= now:
            result.append(heapq.heappop(self._queue)[2])
        return result


