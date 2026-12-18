"""Seeded random scenario generation and static reachability checks."""

from dataclasses import asdict, dataclass, replace
from math import dist

import numpy as np


@dataclass(frozen=True)
class RandomScenario:
    seed: int
    robot_starts: dict[str, tuple[float, float, float]]
    worker_start: tuple[float, float]
    worker_waypoints: tuple[tuple[float, float], ...]
    worker_dwell_seconds: tuple[float, ...]
    worker_speed_mps: float
    help_request_times: tuple[float, ...]
    help_stop_seconds: tuple[float, ...]
    parking_spots: dict[str, tuple[float, float]]
    work_spots: tuple[tuple[float, float], ...]
    deliveries: tuple[dict, ...]

    def to_dict(self):
        return asdict(self)


def _free_grid_points(planner):
    points = []
    for x in np.arange(-3.2, 3.201, 0.4):
        for y in np.arange(-3.2, 3.201, 0.4):
            point = (round(float(x), 2), round(float(y), 2))
            if planner.plan(point, point, None, ()) is not None:
                points.append(point)
    return points


def _reachable(planner, start, goal):
    return planner.plan(start, goal, None, ()) is not None


def create_random_scenario(seed: int, duration: float, planner, robot_names):
    """Create one repeatable scenario with valid starts, tasks, and help goals."""
    rng = np.random.default_rng(seed)
    free_points = _free_grid_points(planner)
    worker_start = (round(float(rng.uniform(-2.4, 2.4)), 2), -3.0)
    minimum_worker_clearance = planner.human_safety_radius + planner.robot_radius

    starts = None
    for candidate_index in rng.permutation(len(free_points)):
        candidate = free_points[int(candidate_index)]
        if dist(candidate, worker_start) < minimum_worker_clearance:
            continue
        selected = [candidate]
        for other_index in rng.permutation(len(free_points)):
            other = free_points[int(other_index)]
            if dist(other, worker_start) >= minimum_worker_clearance and all(
                dist(other, position) >= planner.other_robot_radius for position in selected
            ):
                selected.append(other)
                if len(selected) == len(robot_names):
                    break
        if len(selected) == len(robot_names):
            starts = selected
            break
    if starts is None:
        raise RuntimeError(f"Could not generate valid robot starts for seed {seed}")

    robot_starts = {}
    for name, (x, y), yaw in zip(
        robot_names,
        starts,
        rng.uniform(-np.pi, np.pi, size=len(robot_names)),
    ):
        robot_starts[name] = (float(x), float(y), float(yaw))

    worker_waypoints = (
        worker_start,
        (3.0, -3.0),
        (round(float(rng.uniform(-2.4, 2.4)), 2), -3.0),
        (3.0, -3.0),
    )
    worker_dwell_seconds = tuple(float(value) for value in rng.uniform(2.0, 6.0, size=4))
    worker_speed_mps = 0.45
    help_stop_seconds = tuple(float(value) for value in rng.uniform(6.0, 10.0, size=3))
    parking_spots = {
        robot_names[0]: (-3.0, -1.5),
        robot_names[1]: (0.2, -1.5),
        robot_names[2]: (3.2, -1.5),
    }

    # Three stratified times keep requests spread across the run while the RNG
    # supplies a seed-specific offset within each quarter of the duration.
    jitter = duration / 24.0
    request_times = tuple(
        float((slot * duration / 4.0) + rng.uniform(-jitter, jitter))
        for slot in (1, 2, 3)
    )

    # Stagger work spots across two rows so they do not form a single-file
    # barrier across the aisle. The south row still creates ordinary delivery
    # traffic within 1.2 m of the worker route.
    work_spots = tuple(
        (round(float(x), 1), -1.9 if index % 2 == 0 else -1.1)
        for index, x in enumerate(np.arange(-2.8, 2.81, 0.8))
    )
    if not all(_reachable(planner, start[:2], point) for start in robot_starts.values() for point in work_spots):
        raise RuntimeError(f"A generated work spot is not statically reachable for seed {seed}")

    # Seeded exponential arrivals keep the delivery queue continuously supplied
    # through the requested long run while remaining repeatable by seed.
    arrival_times = []
    next_arrival = float(rng.uniform(0.5, 2.0))
    while next_arrival < duration:
        arrival_times.append(next_arrival)
        next_arrival += float(rng.exponential(4.5))

    deliveries = []
    for index, arrival_time in enumerate(arrival_times):
        pickup_index = int(rng.integers(0, len(work_spots)))
        offsets = [offset for offset in range(1, len(work_spots))]
        rng.shuffle(offsets)
        delivery = next(
            (work_spots[(pickup_index + offset) % len(work_spots)] for offset in offsets
             if _reachable(planner, work_spots[pickup_index], work_spots[(pickup_index + offset) % len(work_spots)])),
            None,
        )
        if delivery is None:
            raise RuntimeError(f"Could not generate a reachable delivery for seed {seed}")
        deliveries.append({
            "task_id": f"random_delivery_{index + 1}",
            "arrival_time": float(arrival_time),
            "pickup": tuple(map(float, work_spots[pickup_index])),
            "delivery": tuple(map(float, delivery)),
            "priority": 1.0,
        })

    # Help goals retain the existing one-metre x-offset and are the only
    # task goals permitted on the worker route; the worker stops at requests.
    help_goals = [(x - 1.0, y) for x, y in worker_waypoints]
    if not all(_reachable(planner, start[:2], goal) for start in robot_starts.values() for goal in help_goals):
        raise RuntimeError(f"A generated help goal is not statically reachable for seed {seed}")

    return RandomScenario(
        seed=int(seed),
        robot_starts=robot_starts,
        worker_start=worker_start,
        worker_waypoints=worker_waypoints,
        worker_dwell_seconds=worker_dwell_seconds,
        worker_speed_mps=worker_speed_mps,
        help_request_times=request_times,
        help_stop_seconds=help_stop_seconds,
        parking_spots=parking_spots,
        work_spots=work_spots,
        deliveries=tuple(deliveries),
    )


def create_busy_scenario(seed: int, duration: float, planner, robot_names, request_interval=40.0):
    """Busy-worker stand-in: shelf work, aisle traffic, and recurring help needs."""
    if request_interval <= 0:
        raise ValueError("request_interval must be positive")
    base = create_random_scenario(seed, duration, planner, robot_names)
    onsets = tuple(float(t) for t in np.arange(30.0, duration, request_interval))
    waypoints = (base.worker_start, (-0.05, -1.12), (3.0, -3.0), (-0.05, -1.12), (3.0, -3.0))
    dwell = (3.0, 6.0, 2.0, 4.0, 2.0)
    stops = tuple(8.0 for _ in onsets)
    return replace(base, worker_waypoints=waypoints, worker_dwell_seconds=dwell,
                   help_request_times=onsets, help_stop_seconds=stops)
