"""Fleet coordination and MCDA-based human-risk action selection."""

import math
import random
import sys
from pathlib import Path

_MCDA_DIR = str(Path(__file__).resolve().parents[1] / "MCDA")
if _MCDA_DIR not in sys.path:
    sys.path.insert(0, _MCDA_DIR)

from agents import SafetyAgent, TrafficAgent, UrgencyAgent
from graph import WarehouseDecisionGraph
from models import CandidateAction, EnvironmentContext
from models import CriteriaWeights
from config import (
    FPS, PIXELS_PER_METER, PROXEMIC_INNER_RADIUS, PROXEMIC_OUTER_RADIUS,
    INTENT_CONE_HALF_ANGLE, ROBOT_SPEED, STATE_IDLE, STATE_ALLOCATING,
    STATE_MOVING, STATE_COMPLETED, STATE_PICKING, STATE_YIELDING,
    STATE_REROUTING, MCDA_WEIGHTS, MCDA_SLOW_SPEED_RATIO,
    MCDA_DETOUR_SPEED_RATIO, MCDA_CRUISE_MAX_RISK,
)


class Coordinator:
    """Coordinates tasks and applies MCDA decisions to active robot paths."""

    def __init__(self, warehouse, robots, humans):
        self.warehouse = warehouse
        self.robots = robots
        self.humans = humans if isinstance(humans, list) else [humans]
        self.frame = 0
        self.risk_map = None
        self.graph = WarehouseDecisionGraph(CriteriaWeights(**MCDA_WEIGHTS))
        for agent in (SafetyAgent(), UrgencyAgent(), TrafficAgent()):
            self.graph.register_agent(agent)
        self.deadline_sec = 45.0
        self.scenario = None
        self.decisions = {}
        self.decision_details = {}
        self._detour_paths = {}
        self._detour_originals = {}

    def set_risk_map(self, risk_map):
        self.risk_map = risk_map

    def set_scenario(self, scenario):
        """Set a repeatable MCDA input scenario, or None for live inputs."""
        self.scenario = scenario
        print(f"[MCDA] Scenario: {scenario or 'live simulation'}", flush=True)

    def update(self):
        self.frame += 1
        for robot in self.robots:
            if robot.state == STATE_IDLE and self.frame % 30 == 0:
                self._assign_task(robot)
                continue
            if robot.state in (STATE_ALLOCATING, STATE_PICKING, STATE_COMPLETED):
                if robot.state in (STATE_PICKING, STATE_COMPLETED):
                    # The robot replaces its active phase path after the
                    # pickup dwell; discard any detour snapshot from the
                    # previous phase so it cannot restore a stale route.
                    self._detour_originals.pop(robot.id, None)
                    self._detour_paths.pop(robot.id, None)
                continue

            closest_human, actual_distance = self._closest_human(robot)
            if closest_human is not None and actual_distance < PROXEMIC_INNER_RADIUS:
                if robot.state != STATE_YIELDING or robot.mcda_action != "EMERGENCY_STOP":
                    robot.set_state(STATE_YIELDING)
                    robot.mcda_action = "EMERGENCY_STOP"
                    robot.mcda_route_risk = self._route_risk(robot.path[robot.path_index:])
                    self.decision_details[robot.id] = {
                        "action": "EMERGENCY_STOP",
                        "state": robot.state,
                        "context": {
                            "human_distance_m": actual_distance / PIXELS_PER_METER,
                            "human_facing": self._is_facing_robot(closest_human, robot),
                            "route_risk": robot.mcda_route_risk,
                            "deadline_sec": self.deadline_sec,
                        },
                        "candidates": [],
                    }
                    self._log(robot, STATE_YIELDING,
                              f"Emergency stop: human H{closest_human.id} at {actual_distance:.0f}px")
                continue

            # Preserve fixed fleet right-of-way as an additional collision guard.
            higher_robot = self._nearby_higher_priority_robot(robot)
            if higher_robot is not None:
                if robot.state != STATE_YIELDING or robot.mcda_action != "ROBOT_YIELD":
                    robot.set_state(STATE_YIELDING)
                    robot.mcda_action = "ROBOT_YIELD"
                    self._log(robot, STATE_YIELDING,
                              f"Yielding to higher-priority Robot R{higher_robot.id}")
                continue

            if robot.state == STATE_YIELDING:
                robot.set_state(STATE_MOVING)

            if robot.state not in (STATE_MOVING, STATE_REROUTING):
                continue
            self._decide_and_apply(robot, closest_human, actual_distance)

    def _closest_human(self, robot):
        if not self.humans:
            return None, float("inf")
        human = min(self.humans,
                    key=lambda h: robot.distance_to(*h.position))
        return human, robot.distance_to(*human.position)

    def _nearby_higher_priority_robot(self, robot):
        for other in self.robots:
            if other.id < robot.id and robot.distance_to(*other.position) < 36.0:
                return other
        return None

    def _is_facing_robot(self, human, robot):
        rx, ry = robot.position
        hx, hy = human.position
        bearing = math.atan2(ry - hy, rx - hx)
        delta = abs((bearing - human.angle + math.pi) % (2 * math.pi) - math.pi)
        return delta <= math.radians(INTENT_CONE_HALF_ANGLE)

    def _scenario_context(self, distance_m, facing, blocked):
        if self.scenario == "unaware":
            return 2.2, False, False
        if self.scenario == "aware":
            return 3.5, True, False
        if self.scenario == "blocked_detour":
            return 1.2, False, True
        return distance_m, facing, blocked

    def _path_risk(self, path):
        if self.risk_map is None or not path:
            return 0.0
        try:
            samples = []
            for start, end in zip(path, path[1:]):
                dx, dy = end[0] - start[0], end[1] - start[1]
                steps = max(1, int(math.hypot(dx, dy) / 20.0))
                for i in range(steps + 1):
                    t = i / steps
                    samples.append(self.risk_map.risk_at(start[0] + t * dx,
                                                        start[1] + t * dy))
            if not samples:
                samples = [self.risk_map.risk_at(*path[0])]
            return max(0.0, min(1.0, sum(samples) / len(samples)))
        except (AttributeError, IndexError, TypeError, ValueError):
            # A not-yet-initialized or incompatible risk layer must not stop
            # the fleet; geometry and proxemic safety remain available.
            return 0.0

    def _route_risk(self, path):
        return self._path_risk(path)

    def _make_detour(self, robot, human):
        remaining = robot.path[robot.path_index:]
        if not remaining:
            return None
        blocked = set()
        if human is not None:
            blocked.add(self.warehouse.pixel_to_grid(*human.position))
        # Also plan around learned MoD hotspots, so route-risk data can produce
        # a genuinely safer alternative even when the nearest human is not
        # standing directly on the current path.
        if self.risk_map is not None:
            for row, cells in enumerate(self.warehouse.grid):
                for col, _cell in enumerate(cells):
                    x, y = self.warehouse.cell_center(col, row)
                    try:
                        if self.risk_map.risk_at(x, y) >= 0.25:
                            blocked.add((col, row))
                    except (AttributeError, IndexError, TypeError, ValueError):
                        break
        route = self.warehouse.find_path_ara(robot.position, remaining[-1],
                                             blocked_cells=blocked)
        if not route or len(route) < 2:
            return None
        # Treat a route as an alternate only if its grid path differs.
        current_cells = [self.warehouse.pixel_to_grid(*point) for point in remaining]
        detour_cells = [self.warehouse.pixel_to_grid(*point) for point in route]
        if detour_cells == current_cells:
            return None
        return route

    def _decide_and_apply(self, robot, human, distance_px):
        facing = self._is_facing_robot(human, robot) if human else True
        blocked = False
        distance_m, facing, blocked = self._scenario_context(
            distance_px / PIXELS_PER_METER, facing, blocked)
        remaining = robot.path[robot.path_index:]
        route_risk = self._path_risk(remaining)
        route_distance_m = sum(
            math.hypot(b[0] - a[0], b[1] - a[1])
            for a, b in zip(remaining, remaining[1:])
        ) / PIXELS_PER_METER
        nominal_speed_m_s = ROBOT_SPEED * FPS / PIXELS_PER_METER
        slow_speed = nominal_speed_m_s * MCDA_SLOW_SPEED_RATIO
        cruise_time = route_distance_m / max(nominal_speed_m_s, 1e-6)
        slow_time = route_distance_m / max(slow_speed, 1e-6)
        stop = CandidateAction(
            "OPT_STOP", "Emergency Stop", 0.0, 0.0,
            route_risk=route_risk,
            estimated_travel_time_sec=cruise_time,
        )
        slow = CandidateAction("OPT_SLOW", "Slow", slow_speed,
                              0.0, route_risk=route_risk,
                              estimated_travel_time_sec=slow_time)
        candidates = [stop, slow]
        cruise_allowed = (
            distance_m * PIXELS_PER_METER > PROXEMIC_OUTER_RADIUS
            and route_risk <= MCDA_CRUISE_MAX_RISK
        )
        if cruise_allowed:
            candidates.append(CandidateAction(
                "OPT_CRUISE", "Cruise", nominal_speed_m_s, 0.0,
                route_risk=route_risk,
                estimated_travel_time_sec=cruise_time))
        detour = None if blocked else self._make_detour(robot, human)
        if detour:
            detour_risk = self._path_risk(detour)
            route_distance = sum(math.hypot(b[0]-a[0], b[1]-a[1])
                                 for a, b in zip(remaining, remaining[1:]))
            detour_distance = sum(math.hypot(b[0]-a[0], b[1]-a[1])
                                  for a, b in zip(detour, detour[1:]))
            detour_speed = nominal_speed_m_s * MCDA_DETOUR_SPEED_RATIO
            candidates.append(CandidateAction(
                "OPT_DETOUR", "Alternate aisle detour",
                detour_speed, 0.0, route_risk=detour_risk,
                estimated_travel_time_sec=(detour_distance / PIXELS_PER_METER)
                / max(detour_speed, 1e-6)))

        context = EnvironmentContext(
            human_distance_m=max(0.0, distance_m),
            is_human_facing_robot=facing,
            order_deadline_sec=self.deadline_sec,
            alt_aisle_blocked=blocked,
            robot_max_speed_m_s=nominal_speed_m_s,
        )
        winner = self.graph.execute(context, candidates, log=False)
        action_id = winner.action.action_id
        robot.mcda_route_risk = winner.action.route_risk
        robot.mcda_score = winner.composite_score
        robot.mcda_action = action_id

        if action_id == "OPT_STOP":
            robot.set_state(STATE_YIELDING)
            self._restore_original_path(robot)
        elif action_id == "OPT_SLOW":
            self._restore_original_path(robot)
            robot.set_state(STATE_MOVING)
            robot.speed = ROBOT_SPEED * MCDA_SLOW_SPEED_RATIO
        elif action_id == "OPT_CRUISE":
            self._restore_original_path(robot)
            robot.set_state(STATE_MOVING)
            robot.speed = ROBOT_SPEED
        else:
            robot.set_state(STATE_REROUTING)
            robot.speed = ROBOT_SPEED * MCDA_DETOUR_SPEED_RATIO
            if robot.id not in self._detour_originals:
                self._detour_originals[robot.id] = (list(robot.path), robot.path_index)
            if detour is not None:
                old = self._detour_paths.get(robot.id)
                cells_old = [self.warehouse.pixel_to_grid(*p) for p in old] if old else None
                cells_new = [self.warehouse.pixel_to_grid(*p) for p in detour]
                if cells_old != cells_new:
                    robot.path = detour
                    robot.path_index = 0
                    self._detour_paths[robot.id] = detour

        decision = action_id
        rows = []
        for evaluation in getattr(self.graph, "last_evaluations", []):
            rows.append({
                "id": evaluation.action.action_id,
                "name": evaluation.action.name,
                "score": evaluation.composite_score,
                "risk": evaluation.action.route_risk,
                "scores": dict(evaluation.agent_scores),
                "speed_m_s": evaluation.action.speed_m_s,
            })
        self.decision_details[robot.id] = {
            "action": action_id,
            "state": robot.state,
            "context": {
                "human_distance_m": context.human_distance_m,
                "human_facing": context.is_human_facing_robot,
                "route_risk": winner.action.route_risk,
                "deadline_sec": context.order_deadline_sec,
            },
            "candidates": rows,
        }
        if self.decisions.get(robot.id) != decision:
            self.decisions[robot.id] = decision
            print(f"[MCDA] R{robot.id}: {action_id} | score={winner.composite_score:.3f} "
                  f"| route risk={winner.action.route_risk:.3f}", flush=True)

    def _restore_original_path(self, robot):
        original = self._detour_originals.pop(robot.id, None)
        self._detour_paths.pop(robot.id, None)
        if original:
            path, _ = original
            if path:
                idx = min(range(len(path)),
                          key=lambda i: math.hypot(path[i][0]-robot.x,
                                                   path[i][1]-robot.y))
                robot.path = path
                robot.path_index = idx

    def _assign_task(self, robot):
        if not self.warehouse.pickup_points or not self.warehouse.dropoff_points:
            return
        pickup = random.choice(self.warehouse.pickup_points)
        dropoff = random.choice(self.warehouse.dropoff_points)
        pickup_px = self.warehouse.cell_center(*pickup)
        dropoff_px = self.warehouse.cell_center(*dropoff)
        path_a = self.warehouse.find_path_ara(robot.position, pickup_px)
        path_b = self.warehouse.find_path_ara(pickup_px, dropoff_px)
        if path_a and path_b:
            label = f"PICK({pickup})->DROP({dropoff})"
            robot.assign_task(path_a, path_b, label)
            self._log(robot, STATE_ALLOCATING, f"Task assigned: {label}")

    def _log(self, robot, new_state, reason):
        print(f"[COORDINATOR] Robot R{robot.id}  "
              f"{robot.prev_state:>10s} -> {new_state:<10s} | {reason}",
              flush=True)
