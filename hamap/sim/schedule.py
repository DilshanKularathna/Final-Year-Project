"""Time-dependent human-zone activity and behavior-shift scenarios."""

from dataclasses import dataclass


@dataclass(frozen=True)
class Schedule:
    busy_start_hour: float = 8.0
    busy_end_hour: float = 16.0
    afternoon_after_day: int = 3
    busy_start_after: float = 13.0
    busy_end_after: float = 21.0
    people_busy: int = 4
    people_quiet: int = 1

    def active_people(self, timestamp: float, behavior_change: bool = False) -> int:
        day = int(timestamp // 86400)
        hour = (timestamp % 86400) / 3600
        start, end = self.busy_start_hour, self.busy_end_hour
        if behavior_change and day >= self.afternoon_after_day:
            start, end = self.busy_start_after, self.busy_end_after
        busy = start <= hour < end
        # Repeated breaks emulate low-activity windows during a shift.
        on_break = busy and (int(timestamp // 3600) % 4 == 2) and (timestamp % 3600 < 600)
        return self.people_quiet if (not busy or on_break) else self.people_busy

    def hour_slot_period(self, timestamp: float, index: int) -> float:
        """Zone visit intensity used for synthetic ground-truth occupancy."""
        hour = (timestamp % 86400) / 3600
        return (0.65 if 8 <= hour < 16 else 0.08) * (1.0 if index % 2 == 0 else 0.65)

