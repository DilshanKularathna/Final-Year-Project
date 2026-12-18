"""Simple motion-only responder score for the B2 baseline."""

from math import hypot


def motion_cost(path, human_position, human_velocity, horizon=4.0, samples=5):
    """Mean distance from predicted worker positions to the candidate robot path."""
    if not path:
        return float("inf")
    points = [tuple(map(float, p)) for p in path]
    distances = []
    for i in range(1, samples + 1):
        t = horizon * i / samples
        hx = human_position[0] + human_velocity[0] * t
        hy = human_position[1] + human_velocity[1] * t
        distances.append(min(hypot(hx - x, hy - y) for x, y in points))
    return sum(distances) / len(distances)
