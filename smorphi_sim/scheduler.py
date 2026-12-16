"""MuJoCo-independent task allocation and lifecycle for the warehouse."""

from dataclasses import dataclass
from math import hypot, inf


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

    def goal(self):
        if self.kind == "HUMAN_HELP":
            return self.delivery
        return self.pickup if self.stage == "pickup" else self.delivery


class TaskScheduler:
    def __init__(self, planner, allocator: str = "auction"):
        if allocator not in {"auction", "nearest"}:
            raise ValueError(f"Unknown allocator: {allocator}")
        self.planner = planner
        self.allocator = allocator
        self.tasks: list[WarehouseTask] = []
        self.assignments: dict[str, WarehouseTask] = {}
        self.completed: list[WarehouseTask] = []
        self.request_wait_times: list[float] = []
        self.events: list[dict] = []
        # The selected robots have a fixed single-unit body and no hinge actuators.
        self.single_unit_morph_cost = 0.0

    def add_task(self, task: WarehouseTask):
        if any(existing.task_id == task.task_id for existing in self.tasks):
            return
        self.tasks.append(task)
        self._record_event("task_created", task, task.created_at)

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

    def dispatch(self, robot_positions, human_position, now: float = 0.0):
        if self.allocator == "nearest":
            self._dispatch_nearest(robot_positions, now)
        else:
            self._dispatch_auction(robot_positions, human_position, now)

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
                    distance = self.task_distance(position, task.goal())
                    eligible.append((distance, robot_name, current))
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
        if task.kind == "HUMAN_HELP":
            self.request_wait_times.append(max(0.0, now - task.created_at))
        return "COMPLETED"

    def task_for(self, robot_name: str):
        return self.assignments.get(robot_name)

    @property
    def completed_count(self):
        return len(self.completed)

    @staticmethod
    def task_distance(a, b):
        return hypot(a[0] - b[0], a[1] - b[1])
