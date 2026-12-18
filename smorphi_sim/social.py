"""Activity space, responder cost (T1) and proxemic budget (T2).

No MuJoCo imports. All numbers are PROVISIONAL, not taken from the literature.
"""
from math import cos, sin, pi, dist, ceil

ZONES = {  # metres from the worker's centre: (front, sides, back)
    "working": (1.4, 1.6, 1.8),
    "idle": (1.3, 1.3, 1.3),
    "walking": (2.0, 1.3, 1.2),
}
CAPACITY = {"working": 1, "walking": 1, "idle": 2}   # k_h
W1, W2, W3, LAMBDA = 1.0, 0.5, 5.0, 5.0
ROBOT_RADIUS = 0.12        # half the diagonal of a 0.17 m chassis
APPROACH_ALLOWANCE = 0.8   # path length inside A_h needed to reach the worker


def activity_space(pos, heading, activity, n=32):
    """Polygon A_h as a list of (x, y). heading is in radians from +x."""
    front, side, back = ZONES[activity]
    points = []
    for i in range(n):
        a = 2 * pi * i / n
        x = (front if cos(a) >= 0 else back) * cos(a)
        y = side * sin(a)
        points.append((pos[0] + x * cos(heading) - y * sin(heading),
                       pos[1] + x * sin(heading) + y * cos(heading)))
    return points


def _segment_distance(p, a, b):
    ax, ay = b[0] - a[0], b[1] - a[1]
    length2 = ax * ax + ay * ay
    t = 0.0 if length2 == 0 else max(0.0, min(1.0, ((p[0] - a[0]) * ax + (p[1] - a[1]) * ay) / length2))
    return dist(p, (a[0] + t * ax, a[1] + t * ay))


def intersects(point, polygon, radius=0.0):
    """True if a disc of this radius at point overlaps the polygon."""
    inside = False
    for a, b in zip(polygon, polygon[1:] + polygon[:1]):
        if _segment_distance(point, a, b) <= radius:
            return True
        if (a[1] > point[1]) != (b[1] > point[1]):
            if point[0] < a[0] + (point[1] - a[1]) * (b[0] - a[0]) / (b[1] - a[1]):
                inside = not inside
    return inside


def length_inside(path, polygon, step=0.02):
    """Length of a path [(x, y), ...] that lies inside the polygon."""
    total = 0.0
    for a, b in zip(path, path[1:]):
        length = dist(a, b)
        n = max(1, ceil(length / step))
        for i in range(n):
            t = (i + 0.5) / n
            if intersects((a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1])), polygon):
                total += length / n
    return total


def occupancy(robot_positions, polygon):
    return sum(intersects(p, polygon, ROBOT_RADIUS) for p in robot_positions)


def budget_cost(occ, k, lam=LAMBDA):
    return 0.0 if occ < k else lam * (occ - k + 1)


def assignment_cost(path, speed, preempt_s, polygon, others, activity, w2=W2, w3=W3):
    """C(i,h) in seconds, plus the budget penalty if this path enters A_h.

    preempt_s: remaining time of the robot's current task (0 if idle).
    others: positions of the OTHER robots.
    """
    travel = sum(dist(a, b) for a, b in zip(path, path[1:])) / speed
    inside = length_inside(path, polygon)
    crosses = 1.0 if inside > APPROACH_ALLOWANCE else 0.0
    penalty = budget_cost(occupancy(others, polygon), CAPACITY[activity]) if inside > 0 else 0.0
    return W1 * travel + w2 * preempt_s + w3 * crosses + penalty


def select_responder(costs):
    """costs: {robot_id: C}. Lowest cost wins; ties go to the lowest id."""
    return min(costs, key=lambda r: (costs[r], r)) if costs else None
