"""Right-of-way between robots. Same rule for every allocator.

Without it, two robots meeting head-on dodge to the same side together and
oscillate, and a robot parked on another's goal blocks it for good.
"""
from math import cos, dist, hypot, pi, sin

CLEAR = 0.5           # centre distance a lower-priority robot keeps (m)
WORKER_CLEAR = 1.0    # never back off to closer than this to the worker (m)


def priority_order(names, task_of):
    """Help responder first, then robots with a task, then idle; ties by name."""
    def key(name):
        task = task_of(name)
        rank = 2 if task is None else 0 if task.kind == "HUMAN_HELP" else 1
        return rank, name
    return sorted(names, key=key)


def back_off(name, order, positions, goal_of, worker, planner):
    """Unit direction to move in to give way, or None to carry on as planned."""
    me = positions[name]
    my_goal = goal_of(name)
    push_x = push_y = 0.0
    for other in order[:order.index(name)]:
        points = [positions[other]]
        goal = goal_of(other)
        # Also vacate a higher-priority robot's goal, unless we are going there too.
        if goal is not None and (my_goal is None or dist(my_goal, goal) >= CLEAR):
            points.append(goal)
        for point in points:
            gap = dist(me, point)
            if gap < CLEAR:
                push_x += (me[0] - point[0]) / max(gap, 1e-6) * (CLEAR - gap)
                push_y += (me[1] - point[1]) / max(gap, 1e-6) * (CLEAR - gap)
    size = hypot(push_x, push_y)
    if size < 1e-9:
        return None
    ux, uy = push_x / size, push_y / size
    # Try straight away first, then turn until a free direction is found.
    for turn in (0, pi / 4, -pi / 4, pi / 2, -pi / 2, 3 * pi / 4, -3 * pi / 4):
        dx, dy = ux * cos(turn) - uy * sin(turn), ux * sin(turn) + uy * cos(turn)
        ahead = (me[0] + 0.2 * dx, me[1] + 0.2 * dy)
        cell = planner._to_cell(ahead)
        if not planner._inside_grid(cell) or cell in planner.static_occupancy:
            continue
        if dist(ahead, worker) < WORKER_CLEAR and dist(ahead, worker) < dist(me, worker):
            continue
        if any(dist(ahead, positions[o]) < 0.28 and dist(ahead, positions[o]) < dist(me, positions[o])
               for o in positions if o != name):
            continue
        return dx, dy
    return 0.0, 0.0
