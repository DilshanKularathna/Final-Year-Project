"""Fast human keep-out mask and map-triggered replanning rules (Section 8)."""

import numpy as np


def keepout_mask(centers: np.ndarray, humans: list[tuple[float, float, float]],
                 now: float, tau_visible: float = 1.0, radius: float = 1.0) -> np.ndarray:
    """Mark cells within radius of any detection no older than tau_visible."""
    xy = np.asarray(centers, dtype=float)
    mask = np.zeros(xy.shape[:2], dtype=bool)
    for x, y, timestamp in humans:
        age = max(0.0, now - timestamp)
        if age <= tau_visible:
            mask |= np.sum((xy - (x, y)) ** 2, axis=-1) <= radius ** 2
    return mask


def should_replan(path: list[tuple[int, int]], keepout: np.ndarray,
                  old_max_risk: float, new_max_risk: float,
                  delta_risk: float, elapsed: float, minimum_period: float) -> bool:
    """Implement the keep-out intersection, risk-change, or timeout trigger."""
    hit = any(0 <= r < keepout.shape[0] and 0 <= c < keepout.shape[1] and keepout[r, c]
              for r, c in path)
    return hit or abs(new_max_risk - old_max_risk) > delta_risk or elapsed >= minimum_period

