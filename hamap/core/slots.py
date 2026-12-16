"""Time-of-day slots and fixed bins (Section 3)."""

from dataclasses import dataclass
import math


@dataclass(frozen=True)
class SlotConfig:
    slots_per_day: int = 24
    seconds_per_day: float = 86400.0
    bin_seconds: float = 1.0

    def __post_init__(self) -> None:
        if self.slots_per_day < 1 or self.seconds_per_day <= 0 or self.bin_seconds <= 0:
            raise ValueError("slot and bin durations must be positive")


def time_slot(timestamp: float, config: SlotConfig = SlotConfig()) -> int:
    """Return zero-based hourly/shift slot ``floor((t mod day)/slot_length)``."""
    within_day = timestamp % config.seconds_per_day
    return min(config.slots_per_day - 1,
               int(within_day * config.slots_per_day / config.seconds_per_day))


def bin_index(timestamp: float, config: SlotConfig = SlotConfig()) -> int:
    """Return the absolute bin number containing ``timestamp``."""
    return math.floor(timestamp / config.bin_seconds)
