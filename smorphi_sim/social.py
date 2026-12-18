"""Activity space, responder cost (T1) and proxemic budget (T2).

No MuJoCo imports. All numbers are PROVISIONAL, not taken from the literature.
"""
from math import cos, sin, pi, dist, ceil, hypot

ZONES = {  # metres from the worker's centre: (front, sides, back)
    "working": (1.4, 1.6, 1.8),
    "idle": (1.3, 1.3, 1.3),
    "walking": (2.0, 1.3, 1.2),
}
CAPACITY = {"working": 1, "walking": 1, "idle": 2,
            "SHELF_PICKING": 1, "IDLE": 2, "WALKING": 2, "REQUESTING_HELP": 2}  # provisional k_h
W1, W2, W3, LAMBDA = 1.0, 0.5, 5.0, 5.0
ROBOT_RADIUS = 0.12        # half the diagonal of a 0.17 m chassis
APPROACH_ALLOWANCE = 0.8   # path length inside A_h needed to reach the worker

# Placeholder radii in metres; provisional and not literature-derived.
ACTIVITY_RADII = {
    "IDLE": 0.9,
    "SHELF_PICKING": 1.2,
    "WALKING": 0.7,
    "REQUESTING_HELP": 0.9,
}
ACTIVITY_CAPACITY = {"SHELF_PICKING": 1, "IDLE": 2, "WALKING": 2, "REQUESTING_HELP": 2}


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


def activity_scaled_space(pos, activity, n=32):
    """Placeholder circular activity-scaled A_h; default activity_space is unchanged."""
    radius = ACTIVITY_RADII.get(activity, ACTIVITY_RADII["IDLE"])
    return [(pos[0] + radius * cos(2 * pi * i / n),
             pos[1] + radius * sin(2 * pi * i / n)) for i in range(n)]


def capacity_for_activity(activity):
    """Provisional k_h for the activity-scaled space option."""
    return ACTIVITY_CAPACITY.get(activity, 2)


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


def _cross(a, b):
    return a[0] * b[1] - a[1] * b[0]


def _ray_polygon_intersections(origin, direction, polygon):
    hits = []
    for a, b in zip(polygon, polygon[1:] + polygon[:1]):
        edge = (b[0] - a[0], b[1] - a[1])
        offset = (a[0] - origin[0], a[1] - origin[1])
        denominator = _cross(direction, edge)
        if abs(denominator) <= 1e-12:
            continue
        t = _cross(offset, edge) / denominator
        u = _cross(offset, direction) / denominator
        if t >= -1e-9 and -1e-9 <= u <= 1.0 + 1e-9:
            hits.append((max(0.0, t), (origin[0] + max(0.0, t) * direction[0],
                                         origin[1] + max(0.0, t) * direction[1])))
    return [point for _, point in sorted(hits, key=lambda hit: hit[0])]


def _path_last_entry(path, polygon):
    """Return the last outside-to-inside crossing on a polyline."""
    last_entry = None
    for a, b in zip(path, path[1:]):
        direction = (b[0] - a[0], b[1] - a[1])
        hits = []
        for p, q in zip(polygon, polygon[1:] + polygon[:1]):
            edge = (q[0] - p[0], q[1] - p[1])
            offset = (p[0] - a[0], p[1] - a[1])
            denominator = _cross(direction, edge)
            if abs(denominator) <= 1e-12:
                continue
            t = _cross(offset, edge) / denominator
            u = _cross(offset, direction) / denominator
            if -1e-9 <= t <= 1.0 + 1e-9 and -1e-9 <= u <= 1.0 + 1e-9:
                hits.append(max(0.0, min(1.0, t)))
        for t in sorted(set(hits)):
            after = min(1.0, t + 1e-6)
            sample = (a[0] + after * direction[0], a[1] + after * direction[1])
            if intersects(sample, polygon):
                last_entry = (a[0] + t * direction[0], a[1] + t * direction[1])
    return last_entry


def avoidable_crossing(path, polygon, human_position, approach_pose, tolerance=0.15, mode="binary"):
    """Post hoc X variant: discount the intended straight final approach into A_h.

    ``binary`` returns 1 for a wrong-side entry or excess in-zone path; ``length``
    returns that excess plus wrong-side entry distance, in metres.
    """
    if not path or not polygon:
        return 0.0
    goal = tuple(map(float, approach_pose))
    outward = (goal[0] - human_position[0], goal[1] - human_position[1])
    norm = hypot(*outward)
    if norm <= 1e-12:
        return 0.0
    outward = (outward[0] / norm, outward[1] / norm)
    intended_hits = _ray_polygon_intersections(goal, outward, polygon)
    if not intended_hits:
        return 0.0
    intended_entry = intended_hits[0]
    final_length = hypot(goal[0] - intended_entry[0], goal[1] - intended_entry[1])
    actual_entry = _path_last_entry(path, polygon)
    if actual_entry is None:
        return 0.0
    entry_deviation = hypot(actual_entry[0] - intended_entry[0], actual_entry[1] - intended_entry[1])
    excess = max(0.0, length_inside(path, polygon) - final_length)
    avoidable_length = max(0.0, excess - tolerance) + max(0.0, entry_deviation - tolerance)
    if mode == "length":
        return avoidable_length
    if mode != "binary":
        raise ValueError(f"Unknown avoidable crossing mode: {mode}")
    return float(avoidable_length > 0.0)


def occupancy(robot_positions, polygon):
    return sum(intersects(p, polygon, ROBOT_RADIUS) for p in robot_positions)


def budget_cost(occ, k, lam=LAMBDA):
    return 0.0 if occ < k else lam * (occ - k + 1)


def assignment_cost(path, speed, preempt_s, polygon, others, activity, w2=W2, w3=W3,
                    crossing="binary", human_position=None, w1=W1, k_h=None, lam=LAMBDA):
    """C(i,h) in seconds, plus the budget penalty if this path enters A_h.

    preempt_s: remaining time of the robot's current task (0 if idle).
    others: positions of the OTHER robots.
    """
    travel = sum(dist(a, b) for a, b in zip(path, path[1:])) / speed
    inside = length_inside(path, polygon)
    x_binary = 1.0 if inside > APPROACH_ALLOWANCE else 0.0
    if crossing == "binary":
        crosses = x_binary
    elif crossing == "avoidable":
        crosses = avoidable_crossing(path, polygon, human_position, path[-1], mode="binary")
    elif crossing == "avoidable_length":
        crosses = avoidable_crossing(path, polygon, human_position, path[-1], mode="length")
    else:
        raise ValueError(f"Unknown crossing mode: {crossing}")
    capacity = CAPACITY[activity] if k_h is None else int(k_h)
    penalty = budget_cost(occupancy(others, polygon), capacity, lam) if inside > 0 else 0.0
    return w1 * travel + w2 * preempt_s + w3 * crosses + penalty


def select_responder(costs):
    """costs: {robot_id: C}. Lowest cost wins; ties go to the lowest id."""
    return min(costs, key=lambda r: (costs[r], r)) if costs else None
