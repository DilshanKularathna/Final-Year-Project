"""Pure-Python Mamdani-style readiness estimate (provisional rules)."""

from math import isfinite


def triangular(x, a, b, c):
    if x < a or x > c:
        return 0.0
    if x == b:
        return 1.0
    if x < b:
        return 1.0 if a == b else (x - a) / (b - a)
    return 1.0 if b == c else (c - x) / (c - b)


def readiness(dwell_s, orientation, activity, gesture=0.0, speed_mps=0.0):
    """Return r_h in [0,1]; inputs are dwell seconds and normalized [0,1] cues."""
    dwell = max(0.0, min(1.0, float(dwell_s) / 8.0))
    orient = max(0.0, min(1.0, float(orientation)))
    gesture = max(0.0, min(1.0, float(gesture)))
    stationary = max(0.0, min(1.0, 1.0 - float(speed_mps) / 0.6))
    if not all(isfinite(v) for v in (dwell, orient, gesture, stationary)):
        return 0.0

    # Provisional Mamdani rules: short/away/no gesture -> low; mixed cues -> medium;
    # long dwell + robot-facing orientation or an explicit hand raise -> high.
    low = min(1.0 - dwell, 1.0 - orient, 1.0 - gesture)
    medium = max(min(dwell, 1.0 - orient), min(1.0 - dwell, orient))
    if activity == "SHELF_PICKING":
        medium = max(medium, min(dwell, 0.7))
    high = max(gesture, min(dwell, orient, stationary))

    # Centroid defuzzification over clipped triangular output sets.
    xs = [i / 100.0 for i in range(101)]
    numerator = denominator = 0.0
    for x in xs:
        mu = max(
            min(low, triangular(x, 0.0, 0.0, 0.5)),
            min(medium, triangular(x, 0.2, 0.5, 0.8)),
            min(high, triangular(x, 0.5, 1.0, 1.0)),
        )
        numerator += x * mu
        denominator += mu
    return numerator / denominator if denominator else 0.0
