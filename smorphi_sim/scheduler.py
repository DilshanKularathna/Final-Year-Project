"""MuJoCo-independent task allocation and lifecycle for the warehouse."""

from dataclasses import dataclass
from math import hypot, inf

from social import (
    APPROACH_ALLOWANCE, LAMBDA, W1, W2, W3, assignment_cost, avoidable_crossing, length_inside,
    occupancy,
)
from motion_baseline import motion_cost

ROBOT_SPEED = 0.65


@dataclass
class WarehouseTask:
    task_id: str
    kind: str
    pickup: tuple[float, float] | None
    delivery: tuple[float, float]
    priority: float
    created_at: float
    stage: str = "pickup"
    assigned_robot: str | None = None
    completed: bool = False
    triggered_at: float | None = None
    true_onset: float | None = None
    false_dispatch: bool = False

    def goal(self):
        if self.kind == "HUMAN_HELP":
            return self.delivery
        return self.pickup if self.stage == "pickup" else self.delivery


class TaskScheduler:
    def __init__(self, planner, allocator: str = "auction", w1=W1, w2=W2, w3=W3,
                 crossing="binary", k_h=None, budget_lambda=LAMBDA):
        if allocator not in {"auction", "nearest", "proposed", "motion"}:
            raise ValueError(f"Unknown allocator: {allocator}")
        self.planner = planner
        self.allocator = allocator
        self.w1 = float(w1)
        self.w2 = float(w2)
        self.w3 = float(w3)
        self.k_h = k_h
        self.budget_lambda = float(budget_lambda)
        if crossing not in {"binary", "avoidable", "avoidable_length"}:
            raise ValueError(f"Unknown crossing mode: {crossing}")
        self.crossing = crossing
        self.tasks: list[WarehouseTask] = []
        self.assignments: dict[str, WarehouseTask] = {}
        self.completed: list[WarehouseTask] = []
        self.request_wait_times: list[float] = []
        self.trigger_wait_times: list[float] = []
        self.events: list[dict] = []
        # The selected robots have a fixed single-unit body and no hinge actuators.
        self.single_unit_morph_cost = 0.0
        self.zone = None  # (polygon A_h, activity), set each control step

    def add_task(self, task: WarehouseTask):
        if any(existing.task_id == task.task_id for existing in self.tasks):
            return
        self.tasks.append(task)
        self._record_event(
            "task_created", task, task.triggered_at if task.triggered_at is not None else task.created_at,
            true_onset=task.true_onset, triggered_at=task.triggered_at,
            false_dispatch=task.false_dispatch,
        )

    def _record_event(self, event_type, task, now, **details):
        self.events.append({
            "event": event_type,
            "time": float(now),
            "task_id": task.task_id,
            "task_kind": task.kind,
            **details,
        })

    def drain_events(self):
        events, self.events = self.events, []
        return events

    def _assign(self, robot_name, task, now):
        task.assigned_robot = robot_name
        self.assignments[robot_name] = task
        self._record_event("task_assigned", task, now, robot_id=robot_name)

    def _route(self, start, goal, human_position, other_positions):
        path = self.planner.plan(start, goal, human_position, other_positions)
        if path is None:
            return inf, inf
        distance = self.planner.path_length(path)
        safety = self.planner.safety_cost(path, human_position)
        return distance, safety

    def _bid_cost(self, robot_name, robot_position, task, robot_positions, human_position):
        others = [pos for name, pos in robot_positions.items() if name != robot_name]
        goal = task.goal()
        first_distance, first_safety = self._route(robot_position, goal, human_position, others)
        if first_distance == inf:
            return inf

        total_distance = first_distance
        total_safety = first_safety
        if task.kind != "HUMAN_HELP" and task.stage == "pickup":
            second_distance, second_safety = self._route(task.pickup, task.delivery, human_position, others)
            if second_distance == inf:
                return inf
            total_distance += second_distance
            total_safety += second_safety

        return total_distance + total_safety + self.single_unit_morph_cost - 2.0 * task.priority

    def dispatch(self, robot_positions, human_position, now: float = 0.0, human_velocity=(0.0, 0.0)):
        self.dispatch_time = now
        if self.allocator == "motion":
            self.human_position = human_position
            self.human_velocity = human_velocity
            self._dispatch_motion(robot_positions, now)
            return
        if self.allocator in ("nearest", "proposed"):
            self.human_position = human_position
            self._dispatch_nearest(robot_positions, now)
        else:
            self._dispatch_auction(robot_positions, human_position, now)

    def _dispatch_motion(self, robot_positions, now):
        urgent = sorted((t for t in self.tasks if not t.completed and t.assigned_robot is None
                         and t.kind == "HUMAN_HELP"), key=lambda t: -t.priority)
        for task in urgent:
            eligible = []
            for name, pos in robot_positions.items():
                current = self.assignments.get(name)
                can_interrupt = current is not None and current.kind != "HUMAN_HELP" and current.priority < task.priority
                if current is not None and not can_interrupt:
                    continue
                others = [p for n, p in robot_positions.items() if n != name]
                path = self.planner.plan(pos, task.goal(), self.human_position, others)
                score = motion_cost(path, self.human_position, self.human_velocity)
                eligible.append((score, name, current))
            if not eligible:
                continue
            _, name, displaced = min(eligible, key=lambda x: (x[0], x[1]))
            if displaced is not None:
                self.assignments.pop(name)
                displaced.assigned_robot = None
                self._record_event("task_preempted", displaced, now, robot_id=name, interrupted_by=task.task_id)
            self._assign(name, task, now)
        # Delivery allocation remains the existing nearest-distance queue rule.
        self._dispatch_nearest(robot_positions, now)

    def _dispatch_nearest(self, robot_positions, now):
        urgent = sorted(
            (
                task for task in self.tasks
                if not task.completed and task.assigned_robot is None and task.kind == "HUMAN_HELP"
            ),
            key=lambda task: task.priority,
            reverse=True,
        )

        for task in urgent:
            eligible = []
            for robot_name, position in robot_positions.items():
                current = self.assignments.get(robot_name)
                can_interrupt = (
                    current is not None
                    and current.kind != "HUMAN_HELP"
                    and current.priority < task.priority
                )
                if current is None or can_interrupt:
                    if self.allocator == "proposed":
                        score = self._social_cost(robot_name, robot_positions, task, current)
                    else:
                        score = self.task_distance(position, task.goal())
                    eligible.append((score, robot_name, current))
            if not eligible:
                continue

            _, robot_name, displaced = min(eligible, key=lambda item: (item[0], item[1]))
            if displaced is not None:
                self.assignments.pop(robot_name)
                displaced.assigned_robot = None
                self._record_event(
                    "task_preempted",
                    displaced,
                    now,
                    robot_id=robot_name,
                    interrupted_by=task.task_id,
                )
            self._assign(robot_name, task, now)

        free_robots = [name for name in robot_positions if name not in self.assignments]
        while free_robots:
            pending = [task for task in self.tasks if not task.completed and task.assigned_robot is None]
            if not pending:
                break
            candidates = [
                (self.task_distance(robot_positions[name], task.goal()), task_index, name, task)
                for task_index, task in enumerate(pending)
                for name in free_robots
            ]
            distance, _, winner, task = min(candidates, key=lambda item: (item[0], item[1], item[2]))
            if distance == inf:
                break
            self._assign(winner, task, now)
            free_robots.remove(winner)

    def _social_cost(self, name, robot_positions, task, current):
        """C(i,h) in seconds for sending this robot to this help request."""
        position = robot_positions[name]
        others = [p for n, p in robot_positions.items() if n != name]
        goal = task.goal()
        path = (self.planner.plan(position, goal, self.human_position, others)
                or self.planner.plan(position, goal, self.human_position, ()))
        if path is None:
            return inf
        preempt = 0.0
        if current is not None:  # time left on the delivery it would drop
            left = self.task_distance(position, current.goal())
            if current.stage == "pickup":
                left += self.task_distance(current.pickup, current.delivery)
            preempt = left / ROBOT_SPEED
        polygon, activity = self.zone
        travel = self.planner.path_length(path) / ROBOT_SPEED
        crossing_length = length_inside(path, polygon)
        crosses = 1.0 if crossing_length > APPROACH_ALLOWANCE else 0.0
        occ = occupancy(others, polygon)
        cost = assignment_cost(
            path, ROBOT_SPEED, preempt, polygon, others, activity,
            w2=self.w2, w3=self.w3, crossing=self.crossing,
            human_position=self.human_position, w1=self.w1, k_h=self.k_h,
            lam=self.budget_lambda,
        )
        x_avoidable = avoidable_crossing(path, polygon, self.human_position, goal, mode="binary")
        x_avoidable_length = avoidable_crossing(path, polygon, self.human_position, goal, mode="length")
        self._record_event(
            "help_candidate_cost", task, self.dispatch_time,
            robot_id=name, T_travel=travel, T_preempt=preempt,
            X=crosses if self.crossing == "binary" else (x_avoidable if self.crossing == "avoidable" else x_avoidable_length),
            X_binary=crosses, X_avoidable=x_avoidable, X_avoidable_length=x_avoidable_length,
            crossing_mode=self.crossing,
            weighted_preempt=self.w2 * preempt, weighted_crossing=self.w3 * crosses,
            crossing_length_m=crossing_length, occupancy=occ,
            total_cost=cost, path_length_m=self.planner.path_length(path),
            goal=list(goal), current_task=current.task_id if current else None,
        )
        return cost

    def _dispatch_auction(self, robot_positions, human_position, now):
        free_robots = [name for name in robot_positions if name not in self.assignments]
        urgent = sorted(
            (
                task for task in self.tasks
                if not task.completed and task.assigned_robot is None and task.kind == "HUMAN_HELP"
            ),
            key=lambda task: task.priority,
            reverse=True,
        )

        for task in urgent:
            if not free_robots:
                eligible = [
                    (name, assigned)
                    for name, assigned in self.assignments.items()
                    if assigned.kind != "HUMAN_HELP" and assigned.priority < task.priority
                ]
                if eligible:
                    robot_name, displaced = min(eligible, key=lambda pair: pair[1].priority)
                    self.assignments.pop(robot_name)
                    displaced.assigned_robot = None
                    self._record_event(
                        "task_preempted",
                        displaced,
                        now,
                        robot_id=robot_name,
                        interrupted_by=task.task_id,
                    )
                    free_robots.append(robot_name)
            if not free_robots:
                continue
            bids = [
                (self._bid_cost(name, robot_positions[name], task, robot_positions, human_position), name)
                for name in free_robots
            ]
            score, winner = min(bids)
            if score < inf:
                self._assign(winner, task, now)
                free_robots.remove(winner)

        while free_robots:
            pending = [task for task in self.tasks if not task.completed and task.assigned_robot is None]
            if not pending:
                break
            bids = []
            for task in pending:
                for name in free_robots:
                    score = self._bid_cost(name, robot_positions[name], task, robot_positions, human_position)
                    bids.append((score, name, task))
            score, winner, task = min(bids, key=lambda bid: bid[0])
            if score == inf:
                break
            self._assign(winner, task, now)
            free_robots.remove(winner)

    def advance(self, robot_name: str, now: float):
        task = self.assignments.get(robot_name)
        if task is None:
            return "NO_TASK"
        if task.kind != "HUMAN_HELP" and task.stage == "pickup":
            previous_stage = task.stage
            task.stage = "delivery"
            self._record_event(
                "task_stage_advanced",
                task,
                now,
                robot_id=robot_name,
                previous_stage=previous_stage,
                stage=task.stage,
            )
            return "PICKED_UP"

        task.completed = True
        task.assigned_robot = None
        self.assignments.pop(robot_name, None)
        self.completed.append(task)
        self._record_event("task_completed", task, now, robot_id=robot_name)
        if task.kind == "HUMAN_HELP" and not task.false_dispatch:
            self.request_wait_times.append(now - task.created_at)
            if task.triggered_at is not None:
                self.trigger_wait_times.append(max(0.0, now - task.triggered_at))
        return "COMPLETED"

    def task_for(self, robot_name: str):
        return self.assignments.get(robot_name)

    @property
    def completed_count(self):
        return len(self.completed)

    @staticmethod
    def task_distance(a, b):
        return hypot(a[0] - b[0], a[1] - b[1])
