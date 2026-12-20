"""Run the three-robot human-aware warehouse simulation."""

import argparse
import csv
import json
import os
from contextlib import nullcontext
from pathlib import Path
import time
import uuid

import mujoco
import mujoco.viewer
import numpy as np

from perception import WarehousePerception
from planner import WarehousePlanner
from random_scenario import create_busy_scenario, create_random_scenario
from readiness import readiness
from scheduler import TaskScheduler, WarehouseTask
from social import (CAPACITY, LAMBDA, ROBOT_RADIUS, activity_space, activity_scaled_space,
                    budget_cost, capacity_for_activity, intersects, occupancy)
from traffic import back_off, priority_order


HERE = Path(__file__).resolve().parent
OUTPUT_DIR = Path(os.environ.get("SMORPHI_OUTPUT_DIR", HERE))
MODEL_PATH = HERE / "warehouse_smorphi.xml"
METRICS_PATH = OUTPUT_DIR / "metrics.csv"
ALLOCATOR_RESULTS_PATH = OUTPUT_DIR / "allocator_results.csv"
RUN_LOG_DIR = OUTPUT_DIR / "run_logs"
ROBOT_NAMES = ("r1_single", "r2_single", "r3_single")
CONTROL_PERIOD = 0.1
ROBOT_CRUISE_SPEED = 0.65
ROBOT_AISLE_SPEED = 0.30


def named_id(model, object_type, name):
    object_id = mujoco.mj_name2id(model, object_type, name)
    if object_id < 0:
        raise ValueError(f"Required model object '{name}' was not found")
    return int(object_id)


def write_metrics(simulated_seconds, scheduler, minimum_distance):
    delivery_count = sum(task.kind == "DELIVERY" for task in scheduler.completed)
    minutes = simulated_seconds / 60.0
    row = {
        "simulated_seconds": round(simulated_seconds, 3),
        "warehouse_deliveries_completed": delivery_count,
        "throughput_tasks_per_min": round(delivery_count / minutes, 3) if minutes else 0.0,
        "human_requests_handled": len(scheduler.request_wait_times),
        "mean_request_wait_seconds": round(float(np.mean(scheduler.trigger_wait_times)), 3)
        if scheduler.trigger_wait_times else 0.0,
        "mean_true_onset_wait_seconds": round(float(np.mean(scheduler.request_wait_times)), 3)
        if scheduler.request_wait_times else 0.0,
        "max_request_wait_seconds": round(max(scheduler.trigger_wait_times), 3)
        if scheduler.trigger_wait_times else 0.0,
        "max_true_onset_wait_seconds": round(max(scheduler.request_wait_times), 3)
        if scheduler.request_wait_times else 0.0,
        "minimum_human_robot_distance_m": round(minimum_distance, 3)
        if np.isfinite(minimum_distance) else "",
    }
    file_exists = METRICS_PATH.exists() and METRICS_PATH.stat().st_size > 0
    with METRICS_PATH.open("a", newline="", encoding="utf-8") as metrics_file:
        writer = csv.DictWriter(metrics_file, fieldnames=row.keys())
        if not file_exists:
            writer.writeheader()
        writer.writerow(row)
    print(f"Metrics appended to {METRICS_PATH}")
    print(row)


def body_pose(data, body_id):
    position = data.xpos[body_id]
    w, x, y, z = data.xquat[body_id]
    yaw = float(np.arctan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z)))
    return {
        "x": float(position[0]),
        "y": float(position[1]),
        "theta": yaw,
    }


def write_task_events(log_file, scheduler, run_id, allocator, seed):
    for event in scheduler.drain_events():
        record = {
            "record_type": "task_event",
            "run_id": run_id,
            "allocator": allocator,
            "seed": seed,
            **event,
        }
        log_file.write(json.dumps(record, separators=(",", ":")) + "\n")


def write_run_summary(
    simulated_seconds,
    scheduler,
    allocator,
    scenario,
    seed,
    robot_seconds_near_worker,
    maximum_robots_near_worker,
    log_path,
    false_dispatch_intrusion=0.0,
):
    help_tasks = [task for task in scheduler.tasks if task.kind == "HUMAN_HELP"]
    completed_help_tasks = [task for task in scheduler.completed if task.kind == "HUMAN_HELP"]
    request_count = len(help_tasks)
    completed_request_count = len(completed_help_tasks)
    wait_time = round(float(np.mean(scheduler.trigger_wait_times)), 3) if scheduler.trigger_wait_times else ""
    true_wait_time = round(float(np.mean(scheduler.request_wait_times)), 3) if scheduler.request_wait_times else ""
    max_trigger_wait = round(max(scheduler.trigger_wait_times), 3) if scheduler.trigger_wait_times else ""
    max_true_wait = round(max(scheduler.request_wait_times), 3) if scheduler.request_wait_times else ""
    delivery_count = sum(task.kind == "DELIVERY" for task in scheduler.completed)
    row = {
        "allocator": allocator,
        "scenario": scenario,
        "seed": seed,
        "simulated_seconds": round(simulated_seconds, 3),
        "help_requests_made": request_count,
        "help_requests_completed": completed_request_count,
        "help_requests_unanswered": request_count - completed_request_count,
        "mean_help_wait_seconds": wait_time,
        "mean_true_onset_wait_seconds": true_wait_time,
        "max_help_wait_seconds": max_trigger_wait,
        "max_true_onset_wait_seconds": max_true_wait,
        "false_dispatches": sum(task.false_dispatch for task in help_tasks),
        "false_dispatch_intrusion_robot_seconds": round(false_dispatch_intrusion, 3),
        "deliveries_completed": delivery_count,
        "robot_seconds_within_1_2m": round(robot_seconds_near_worker, 3),
        "max_robots_within_1_2m": maximum_robots_near_worker,
        "log_file": str(log_path.relative_to(HERE)),
    }
    file_exists = ALLOCATOR_RESULTS_PATH.exists() and ALLOCATOR_RESULTS_PATH.stat().st_size > 0
    if file_exists:
        with ALLOCATOR_RESULTS_PATH.open("r", newline="", encoding="utf-8") as results_file:
            reader = csv.DictReader(results_file)
            old_rows = list(reader)
            old_fields = reader.fieldnames or []
        if old_fields != list(row.keys()):
            temp_path = ALLOCATOR_RESULTS_PATH.with_name(ALLOCATOR_RESULTS_PATH.name + ".tmp")
            with temp_path.open("w", newline="", encoding="utf-8") as results_file:
                writer = csv.DictWriter(results_file, fieldnames=row.keys())
                writer.writeheader()
                for old_row in old_rows:
                    upgraded_row = {field: old_row.get(field, "") for field in row}
                    upgraded_row["scenario"] = old_row.get("scenario") or "scripted"
                    writer.writerow(upgraded_row)
            temp_path.replace(ALLOCATOR_RESULTS_PATH)
    with ALLOCATOR_RESULTS_PATH.open("a", newline="", encoding="utf-8") as results_file:
        writer = csv.DictWriter(results_file, fieldnames=row.keys())
        if not file_exists:
            writer.writeheader()
        writer.writerow(row)
    print(f"Run log written to {log_path}")
    print(f"Allocator results appended to {ALLOCATOR_RESULTS_PATH}")
    print(row)


def create_tasks():
    return [
        WarehouseTask(
            "delivery_A", "DELIVERY", (-2.45, 1.25), (1.55, -2.95), 1.0, 0.0
        ),
        WarehouseTask(
            "delivery_B", "DELIVERY", (-2.45, -1.05), (2.85, -2.95), 1.0, 0.0
        ),
        WarehouseTask(
            "delivery_C", "DELIVERY", (2.65, 2.8), (2.35, -2.95), 1.0, 0.0
        ),
    ]


def create_random_tasks(scenario_spec):
    return [
        WarehouseTask(
            item["task_id"],
            "DELIVERY",
            item["pickup"],
            item["delivery"],
            item["priority"],
            0.0,
        )
        for item in scenario_spec.deliveries
        if item["arrival_time"] <= 0.0
    ]


def set_joint_position(model, data, joint_name, target):
    joint_id = named_id(model, mujoco.mjtObj.mjOBJ_JOINT, joint_name)
    qpos_address = int(model.jnt_qposadr[joint_id])
    body_id = int(model.jnt_bodyid[joint_id])
    axis = model.jnt_axis[joint_id]
    if np.allclose(axis, (1.0, 0.0, 0.0)):
        data.qpos[qpos_address] = float(target) - float(model.body_pos[body_id, 0])
    elif np.allclose(axis, (0.0, 1.0, 0.0)):
        data.qpos[qpos_address] = float(target) - float(model.body_pos[body_id, 1])
    else:
        data.qpos[qpos_address] = float(target)


def set_random_initial_positions(model, data, scenario_spec):
    for index, body_name in enumerate(ROBOT_NAMES, start=1):
        x, y, yaw = scenario_spec.robot_starts[body_name]
        set_joint_position(model, data, f"r{index}_x", x)
        set_joint_position(model, data, f"r{index}_y", y)
        set_joint_position(model, data, f"r{index}_yaw", yaw)
    set_joint_position(model, data, "human_x", scenario_spec.worker_start[0])
    set_joint_position(model, data, "human_y", scenario_spec.worker_start[1])


def distance_to_segment(point, start, end):
    point = np.asarray(point, dtype=float)
    start = np.asarray(start, dtype=float)
    end = np.asarray(end, dtype=float)
    segment = end - start
    length2 = float(np.dot(segment, segment))
    if length2 <= 1e-12:
        return float(np.linalg.norm(point - start))
    fraction = float(np.clip(np.dot(point - start, segment) / length2, 0.0, 1.0))
    return float(np.linalg.norm(point - (start + fraction * segment)))


def choose_recovery_target(position, robot_positions, planner):
    """Choose a nearby staging point north or beside a blocked task route."""
    x, y = map(float, position)
    if y < -1.05:
        candidates = [(x, -1.0), (x + 0.55, -1.0), (x - 0.55, -1.0)]
    else:
        candidates = [(x + 0.55, y), (x - 0.55, y), (x, y + 0.55)]
    others = [tuple(map(float, p)) for p in robot_positions]
    for candidate in candidates:
        cell = planner._to_cell(candidate)
        if not planner._inside_grid(cell) or cell in planner.static_occupancy:
            continue
        if any(distance_to_segment(other, position, candidate) < 0.36 for other in others):
            continue
        return np.asarray(candidate, dtype=float)
    # The first candidate may be the only way out of an enclosed start cell.
    return np.asarray(candidates[0], dtype=float)


def run(
    duration: float = 60.0,
    viewer_enabled: bool = False,
    seed: int = 7,
    allocator: str = "auction",
    scenario: str = "scripted",
    budget: str = "none",
    w2: float = 0.5,
    w3: float = 5.0,
    crossing: str = "binary",
    space: str = "fixed",
    trigger: str = "rule",
    request_interval: float = 40.0,
    theta_r: float = 0.6,
    w1: float = 1.0,
    k_h: int | None = None,
    budget_lambda: float = 5.0,
):
    model = mujoco.MjModel.from_xml_path(str(MODEL_PATH))
    data = mujoco.MjData(model)
    planner = WarehousePlanner()
    scenario_spec = None
    if scenario == "random":
        scenario_spec = create_random_scenario(seed, duration, planner, ROBOT_NAMES)
    elif scenario == "busy":
        scenario_spec = create_busy_scenario(seed, duration, planner, ROBOT_NAMES, request_interval)
    if scenario_spec is not None:
        set_random_initial_positions(model, data, scenario_spec)
    mujoco.mj_forward(model, data)

    perception = WarehousePerception(model, sigma=0.02, seed=seed)
    scheduler = TaskScheduler(planner, allocator=allocator, w1=w1, w2=w2, w3=w3,
                              crossing=crossing, k_h=k_h, budget_lambda=budget_lambda)
    worker_heading = -np.pi / 2  # standing: facing the south wall, as at a rack
    initial_tasks = create_random_tasks(scenario_spec) if scenario_spec is not None else create_tasks()
    for task in initial_tasks:
        scheduler.add_task(task)

    label = allocator + ("+budget" if budget == "soft" else "")
    if crossing != "binary":
        label += f"+X-{crossing}-posthoc"
    run_id = f"{scenario}_{label}_seed{seed}_{time.strftime('%Y%m%dT%H%M%S')}_{uuid.uuid4().hex[:8]}"
    RUN_LOG_DIR.mkdir(parents=True, exist_ok=True)
    OUTPUT_DIR.mkdir(parents=True, exist_ok=True)
    run_log_path = RUN_LOG_DIR / f"run_{run_id}.jsonl"

    robots = {}
    for index, body_name in enumerate(ROBOT_NAMES, start=1):
        robots[body_name] = {
            "body_id": named_id(model, mujoco.mjtObj.mjOBJ_BODY, body_name),
            "vx": named_id(model, mujoco.mjtObj.mjOBJ_ACTUATOR, f"r{index}_vx"),
            "vy": named_id(model, mujoco.mjtObj.mjOBJ_ACTUATOR, f"r{index}_vy"),
            "turn": named_id(model, mujoco.mjtObj.mjOBJ_ACTUATOR, f"r{index}_turn"),
        }
    human_actuators = {
        axis: named_id(model, mujoco.mjtObj.mjOBJ_ACTUATOR, f"human_v{axis}")
        for axis in ("x", "y")
    }
    human_body_id = named_id(model, mujoco.mjtObj.mjOBJ_BODY, "human_worker")

    human_waypoints = (
        np.array([-0.05, -1.12]),
        np.array([2.0, -2.0]),
        # Keep the post-help walk away from the helper robot parked by the packing zone.
        np.array([2.8, -0.8]),
    )
    human_phase = 0
    shelf_pause_until = 0.0
    request_created = False
    scripted_need_onset = None
    stationary_since = None
    fuzzy_false_latched = False
    fuzzy_created_ids = set()
    false_task_ids = set()
    false_dispatch_intrusion = 0.0
    random_waypoint_index = 1
    random_dwell_until = (
        scenario_spec.worker_dwell_seconds[0] if scenario_spec is not None else 0.0
    )
    random_request_index = 0
    random_request_stop_until = 0.0
    random_delivery_index = 0
    minimum_distance = float("inf")
    robot_seconds_near_worker = 0.0
    maximum_robots_near_worker = 0
    cached_plans = {name: None for name in robots}
    cached_task_state = {name: None for name in robots}
    no_path_since = {name: None for name in robots}
    budget_wait_since = {name: None for name in robots}
    last_no_path_log = {name: -float("inf") for name in robots}
    recovery_targets = {name: None for name in robots}
    next_replan = {name: 0.0 for name in robots}
    next_control = 0.0
    last_report = -5.0
    steps = 0
    last_viewer_sync = time.perf_counter()

    viewer_context = mujoco.viewer.launch_passive(model, data) if viewer_enabled else nullcontext(None)
    print(f"Loaded {MODEL_PATH}")
    print(
        f"Running for {duration:.1f} simulation seconds "
        f"({ 'viewer' if viewer_enabled else 'headless' }, allocator={allocator}, scenario={scenario})."
    )

    with run_log_path.open("w", encoding="utf-8") as run_log_file, viewer_context as viewer:
        run_log_file.write(json.dumps({
            "record_type": "scenario_spec",
            "run_id": run_id,
            "allocator": allocator,
            "scenario": scenario,
            "seed": seed,
            "spec": scenario_spec.to_dict() if scenario_spec is not None else None,
        }, separators=(",", ":")) + "\n")
        write_task_events(run_log_file, scheduler, run_id, allocator, seed)
        while data.time < duration and (viewer is None or viewer.is_running()):
            sim_time = data.time

            if sim_time >= next_control:
                snapshot = perception.observe(data)
                human_position = data.xpos[human_body_id, :2].copy()
                human_target = None

                if scenario_spec is not None:
                    while (
                        random_request_index < len(scenario_spec.help_request_times)
                        and sim_time + 1e-12 >= scenario_spec.help_request_times[random_request_index]
                    ):
                        request_time = scenario_spec.help_request_times[random_request_index]
                        help_goal = (float(human_position[0] - 1.0), float(human_position[1]))
                        task_id = f"human_help_{random_request_index + 1}"
                        run_log_file.write(json.dumps({"record_type": "help_need_onset", "run_id": run_id,
                            "seed": seed, "task_id": task_id, "time": request_time,
                            "worker_pose": [float(human_position[0]), float(human_position[1])]}) + "\n")
                        if trigger == "rule" and task_id not in fuzzy_created_ids:
                            scheduler.add_task(WarehouseTask(task_id, "HUMAN_HELP", None, help_goal,
                                10.0, request_time, triggered_at=request_time, true_onset=request_time))
                        random_request_stop_until = max(
                            random_request_stop_until,
                            request_time + scenario_spec.help_stop_seconds[random_request_index],
                        )
                        random_request_index += 1

                if scenario_spec is None:
                    if human_phase == 0:
                        human_target = human_waypoints[0]
                        if np.linalg.norm(human_target - human_position) < 0.12:
                            human_phase = 1
                            shelf_pause_until = sim_time + 4.0
                    elif human_phase == 1:
                        if sim_time >= shelf_pause_until:
                            human_phase = 2
                        else:
                            human_target = None
                    if human_phase == 2:
                        human_target = human_waypoints[1]
                        if np.linalg.norm(human_target - human_position) < 0.12:
                            human_phase = 3
                            scripted_need_onset = sim_time
                            run_log_file.write(json.dumps({"record_type": "help_need_onset", "run_id": run_id,
                                "seed": seed, "task_id": "human_help_1", "time": sim_time,
                                "worker_pose": [float(human_position[0]), float(human_position[1])]}) + "\n")
                            human_target = None
                    elif human_phase == 4:
                        human_target = human_waypoints[2]
                        if np.linalg.norm(human_target - human_position) < 0.12:
                            human_phase = 5
                            human_target = None
                elif sim_time >= max(random_dwell_until, random_request_stop_until):
                    human_target = np.asarray(
                        scenario_spec.worker_waypoints[random_waypoint_index],
                        dtype=float,
                    )
                    if np.linalg.norm(human_target - human_position) < 0.12:
                        random_dwell_until = (
                            sim_time + scenario_spec.worker_dwell_seconds[random_waypoint_index]
                        )
                        random_waypoint_index = (
                            random_waypoint_index + 1
                        ) % len(scenario_spec.worker_waypoints)
                        human_target = None

                if human_target is None:
                    human_velocity = np.zeros(2)
                else:
                    direction = human_target - human_position
                    distance = float(np.linalg.norm(direction))
                    human_speed = scenario_spec.worker_speed_mps if scenario_spec is not None else 0.45
                    human_velocity = direction / distance * human_speed if distance > 1e-9 else np.zeros(2)
                data.ctrl[human_actuators["x"]] = human_velocity[0]
                data.ctrl[human_actuators["y"]] = human_velocity[1]

                robot_positions = {
                    name: data.xpos[robot["body_id"], :2].copy()
                    for name, robot in robots.items()
                }
                if scenario_spec is not None:
                    while (
                        random_delivery_index < len(scenario_spec.deliveries)
                        and sim_time + 1e-12 >= scenario_spec.deliveries[random_delivery_index]["arrival_time"]
                    ):
                        item = scenario_spec.deliveries[random_delivery_index]
                        scheduler.add_task(WarehouseTask(
                            item["task_id"], "DELIVERY", item["pickup"], item["delivery"],
                            item["priority"], item["arrival_time"],
                        ))
                        random_delivery_index += 1
                walking = float(np.linalg.norm(human_velocity)) > 0.12
                worker_heading = (
                    float(np.arctan2(human_velocity[1], human_velocity[0])) if walking else -np.pi / 2
                )
                activity = "walking" if walking else "working"
                activity_label = snapshot.human_intent
                if (trigger == "rule" and scenario_spec is None
                        and snapshot.human_intent == "REQUESTING_HELP" and not request_created):
                    onset = scripted_need_onset if scripted_need_onset is not None else sim_time
                    help_goal = (float(human_position[0] - 1.0), float(human_position[1]))
                    scheduler.add_task(WarehouseTask(
                        f"human_help_{len(scheduler.request_wait_times) + 1}", "HUMAN_HELP", None,
                        help_goal, 10.0, onset, triggered_at=sim_time, true_onset=onset,
                    ))
                    request_created = True
                if trigger == "fuzzy":
                    speed = float(np.linalg.norm(snapshot.human_velocity))
                    stationary_since = sim_time if speed > 0.12 or stationary_since is None else stationary_since
                    nearest = min(robot_positions.values(), key=lambda p: float(np.linalg.norm(p-human_position)))
                    toward = np.asarray(nearest) - human_position
                    facing = np.asarray((np.cos(worker_heading), np.sin(worker_heading)))
                    orientation = (max(0.0, float(np.dot(facing, toward) / max(np.linalg.norm(toward), 1e-9))) + 1.0) / 2.0
                    dwell = max(0.0, sim_time - stationary_since)
                    upcoming = next((t for t in (scenario_spec.help_request_times if scenario_spec else ())
                                     if t - 1.0 <= sim_time <= t + 0.5), None)
                    true_need = (human_phase == 3) if scenario_spec is None else (
                        any(onset <= sim_time <= onset + stop for onset, stop in
                            zip(scenario_spec.help_request_times, scenario_spec.help_stop_seconds)))
                    gesture = 1.0 if true_need or upcoming is not None else 0.0
                    r_h = readiness(dwell, orientation, activity_label, gesture, speed)
                    if r_h < theta_r:
                        fuzzy_false_latched = False
                    if r_h >= theta_r and not fuzzy_false_latched:
                        onset = scripted_need_onset if scenario_spec is None and true_need else upcoming
                        if scenario_spec is not None and true_need:
                            onset = max(t for t in scenario_spec.help_request_times if t <= sim_time)
                        is_false = not true_need and upcoming is None
                        task_id = (f"human_help_{scenario_spec.help_request_times.index(onset)+1}"
                                   if scenario_spec is not None and onset in scenario_spec.help_request_times
                                   else f"human_help_{len(scheduler.request_wait_times)+1}")
                        if is_false:
                            task = WarehouseTask(f"false_{task_id}_{sim_time:.1f}", "HUMAN_HELP", None,
                                (float(human_position[0]-1.0), float(human_position[1])), 10.0,
                                sim_time, triggered_at=sim_time, false_dispatch=True)
                            scheduler.add_task(task)
                            false_task_ids.add(task.task_id)
                            fuzzy_false_latched = True
                        elif task_id not in fuzzy_created_ids:
                            created = sim_time if onset is None else onset
                            task = WarehouseTask(task_id, "HUMAN_HELP", None,
                                (float(human_position[0]-1.0), float(human_position[1])), 10.0,
                                created, triggered_at=sim_time, true_onset=onset)
                            scheduler.add_task(task)
                            fuzzy_created_ids.add(task_id)
                            fuzzy_false_latched = True
                            if scenario_spec is None:
                                request_created = True
                        else:
                            fuzzy_false_latched = True
                        run_log_file.write(json.dumps({"record_type": "readiness", "run_id": run_id,
                            "time": sim_time, "r_h": r_h, "theta_r": theta_r, "gesture": gesture,
                            "orientation": orientation, "dwell_s": dwell, "false_dispatch": is_false}) + "\n")
                zone = (activity_scaled_space(snapshot.human_position, activity_label)
                        if space == "activity" else activity_space(snapshot.human_position, worker_heading, activity))
                budget_activity = activity_label if space == "activity" else activity
                scheduler.zone = (zone, budget_activity)
                scheduler.dispatch(
                    robot_positions, snapshot.human_position, now=sim_time,
                    human_velocity=snapshot.human_velocity,
                )
                write_task_events(run_log_file, scheduler, run_id, allocator, seed)
                if any(task.task_id in false_task_ids for task in scheduler.assignments.values()):
                    false_dispatch_intrusion += occupancy(robot_positions.values(), zone) * CONTROL_PERIOD

                random_yield_robots = set()
                if scenario_spec is not None:
                    route_start = human_position
                    route_end = np.asarray(
                        scenario_spec.worker_waypoints[random_waypoint_index], dtype=float
                    )
                    worker_is_walking = float(np.linalg.norm(human_velocity)) > 0.12
                    if worker_is_walking:
                        for name, position in robot_positions.items():
                            # Start yielding ahead of the worker, with time to
                            # leave the aisle before the worker reaches the robot.
                            if min(
                                distance_to_segment(position, route_start, route_end),
                                abs(float(position[1]) - float(route_end[1])),
                            ) < 1.6:
                                random_yield_robots.add(name)

                # Help-goal stand-off: the worker can drift toward a goal set a moment earlier,
                # leaving it inside the planner's human clearance zone (no path, robot freezes).
                _hp = snapshot.human_position
                _standoff = planner.human_safety_radius + planner.robot_radius + 0.05
                for _help in scheduler.tasks:
                    if _help.kind == "HUMAN_HELP" and not _help.completed:
                        if np.hypot(_help.delivery[0] - _hp[0], _help.delivery[1] - _hp[1]) < _standoff:
                            _help.delivery = (float(_hp[0] - max(1.0, _standoff)), float(_hp[1]))
                order = priority_order(list(robots), scheduler.task_for)
                goal_of = lambda name: (
                    tuple(scheduler.task_for(name).goal()) if scheduler.task_for(name) else None
                )
                modes = {}

                for robot_name, robot in robots.items():
                    task = scheduler.task_for(robot_name)
                    position = robot_positions[robot_name]
                    if scenario_spec is not None and robot_name in random_yield_robots:
                        # Directly step north out of the worker aisle. This
                        # escape must work even when A* cannot find a route.
                        clear_y = -1.5 if float(position[1]) < -1.5 else -1.0
                        if float(position[1]) > -1.0:
                            clear_y = float(position[1]) + 0.4
                        target = np.asarray((float(position[0]), clear_y), dtype=float)
                        task_state = ("yield", robot_name)
                    elif scenario_spec is not None and recovery_targets[robot_name] is not None:
                        target = recovery_targets[robot_name]
                        task_state = ("recovery", robot_name)
                    elif scenario_spec is not None and task is None:
                        target = np.asarray(scenario_spec.parking_spots[robot_name], dtype=float)
                        task_state = ("parking", robot_name)
                    elif task is not None:
                        target = np.asarray(task.goal(), dtype=float)
                        task_state = (task.task_id, task.stage)
                    else:
                        data.ctrl[robot["vx"]] = 0.0
                        data.ctrl[robot["vy"]] = 0.0
                        cached_plans[robot_name] = None
                        cached_task_state[robot_name] = None
                        continue

                    if scenario_spec is not None:
                        modes[robot_name] = (
                            "worker_wait" if robot_name in random_yield_robots else "drive"
                        )
                    if scenario_spec is not None and robot_name not in random_yield_robots:
                        away = back_off(
                            robot_name, order, robot_positions, goal_of,
                            snapshot.human_position, planner,
                        )
                        if away is not None:
                            data.ctrl[robot["vx"]] = away[0] * ROBOT_CRUISE_SPEED
                            data.ctrl[robot["vy"]] = away[1] * ROBOT_CRUISE_SPEED
                            modes[robot_name] = "give_way"
                            recovery_targets[robot_name] = None
                            no_path_since[robot_name] = None
                            cached_plans[robot_name] = None
                            cached_task_state[robot_name] = None
                            continue

                    parking_or_yielding = scenario_spec is not None and (
                        robot_name in random_yield_robots
                        or recovery_targets[robot_name] is not None
                        or task is None
                    )
                    if np.linalg.norm(target - position) <= 0.16:
                        if parking_or_yielding:
                            if recovery_targets[robot_name] is not None:
                                recovery_targets[robot_name] = None
                                no_path_since[robot_name] = None
                                cached_task_state[robot_name] = None
                                run_log_file.write(json.dumps({
                                    "record_type": "recovery_event",
                                    "run_id": run_id,
                                    "allocator": allocator,
                                    "seed": seed,
                                    "time": float(sim_time),
                                    "event": "moved_aside",
                                    "robot_id": robot_name,
                                }, separators=(",", ":")) + "\n")
                            data.ctrl[robot["vx"]] = 0.0
                            data.ctrl[robot["vy"]] = 0.0
                            cached_plans[robot_name] = None
                            cached_task_state[robot_name] = task_state
                            continue
                        result = scheduler.advance(robot_name, sim_time)
                        write_task_events(run_log_file, scheduler, run_id, allocator, seed)
                        if task.kind == "HUMAN_HELP" and result == "COMPLETED":
                            human_phase = 4
                        cached_plans[robot_name] = None
                        cached_task_state[robot_name] = None
                        continue

                    must_replan = (
                        cached_task_state[robot_name] != task_state
                        or sim_time >= next_replan[robot_name]
                    )
                    if must_replan:
                        other_positions = [p for name, p in robot_positions.items() if name != robot_name]
                        penalty = 0.0
                        if budget == "soft" and not (task is not None and task.kind == "HUMAN_HELP"):
                            penalty = budget_cost(
                                occupancy(other_positions, zone),
                                (k_h if k_h is not None else capacity_for_activity(activity_label)) if space == "activity" else (k_h if k_h is not None else CAPACITY[activity]), budget_lambda
                            ) * ROBOT_CRUISE_SPEED / planner.resolution  # seconds -> cells
                        cached_plans[robot_name] = planner.plan(
                            position,
                            target,
                            snapshot.human_position,
                            other_positions,
                            zone=zone,
                            entry_penalty=penalty,
                        )
                        cached_task_state[robot_name] = task_state
                        next_replan[robot_name] = sim_time + 0.4

                    if scenario_spec is not None and robot_name in random_yield_robots:
                        delta_y = float(target[1] - position[1])
                        velocity = np.asarray((0.0, np.sign(delta_y) * ROBOT_CRUISE_SPEED))
                        data.ctrl[robot["vx"]] = velocity[0]
                        data.ctrl[robot["vy"]] = velocity[1]
                        cached_plans[robot_name] = None
                        cached_task_state[robot_name] = task_state
                        continue

                    if scenario_spec is not None and recovery_targets[robot_name] is not None:
                        direction = target - position
                        distance = float(np.linalg.norm(direction))
                        velocity = direction / distance * ROBOT_CRUISE_SPEED if distance > 1e-9 else np.zeros(2)
                        data.ctrl[robot["vx"]] = velocity[0]
                        data.ctrl[robot["vy"]] = velocity[1]
                        cached_plans[robot_name] = None
                        cached_task_state[robot_name] = task_state
                        continue

                    path = cached_plans[robot_name]
                    if not path or len(path) < 2:
                        if scenario_spec is not None:
                            other_positions = [p for name, p in robot_positions.items() if name != robot_name]
                            if no_path_since[robot_name] is None:
                                no_path_since[robot_name] = sim_time
                            if sim_time - last_no_path_log[robot_name] >= 2.0:
                                start_reasons = planner.start_block_reasons(
                                    position, snapshot.human_position, other_positions
                                )
                                run_log_file.write(json.dumps({
                                    "record_type": "planner_event",
                                    "run_id": run_id,
                                    "allocator": allocator,
                                    "seed": seed,
                                    "time": float(sim_time),
                                    "event": "no_path",
                                    "robot_id": robot_name,
                                    "task_id": task.task_id if task is not None else None,
                                    "task_stage": task.stage if task is not None else None,
                                    "start": [float(position[0]), float(position[1])],
                                    "goal": [float(target[0]), float(target[1])],
                                    "start_block_reasons": start_reasons,
                                }, separators=(",", ":")) + "\n")
                                last_no_path_log[robot_name] = sim_time
                            if sim_time - no_path_since[robot_name] >= 1.0:
                                recovery_targets[robot_name] = choose_recovery_target(
                                    position, other_positions, planner
                                )
                                no_path_since[robot_name] = None
                                run_log_file.write(json.dumps({
                                    "record_type": "recovery_event",
                                    "run_id": run_id,
                                    "allocator": allocator,
                                    "seed": seed,
                                    "time": float(sim_time),
                                    "event": "move_aside_started",
                                    "robot_id": robot_name,
                                    "target": recovery_targets[robot_name].tolist(),
                                }, separators=(",", ":")) + "\n")
                        data.ctrl[robot["vx"]] = 0.0
                        data.ctrl[robot["vy"]] = 0.0
                        continue
                    no_path_since[robot_name] = None
                    last_no_path_log[robot_name] = -float("inf")

                    while len(path) > 2 and np.linalg.norm(np.asarray(path[1]) - position) < 0.045:
                        path.pop(1)
                    waypoint = np.asarray(path[1], dtype=float)
                    direction = waypoint - position
                    distance = float(np.linalg.norm(direction))
                    # Pause at the boundary: a non-responder about to enter a full A_h
                    # waits, for at most the penalty it would pay (in seconds).
                    if budget == "soft" and not (task is not None and task.kind == "HUMAN_HELP"):
                        cost = budget_cost(
                            occupancy([p for n, p in robot_positions.items() if n != robot_name], zone),
                            (k_h if k_h is not None else capacity_for_activity(activity_label)) if space == "activity" else (k_h if k_h is not None else CAPACITY[activity]), budget_lambda,
                        )
                        step_ahead = position + direction / max(distance, 1e-9) * 0.15
                        entering = (
                            not intersects(tuple(position), zone, ROBOT_RADIUS)
                            and intersects(tuple(step_ahead), zone, ROBOT_RADIUS)
                        )
                        if cost and entering:
                            if budget_wait_since[robot_name] is None:
                                budget_wait_since[robot_name] = sim_time
                            if sim_time - budget_wait_since[robot_name] < cost:
                                data.ctrl[robot["vx"]] = 0.0
                                data.ctrl[robot["vy"]] = 0.0
                                modes[robot_name] = "budget_wait"
                                continue
                        else:
                            budget_wait_since[robot_name] = None
                    if distance > 1e-9:
                        speed = ROBOT_CRUISE_SPEED
                        lidar = snapshot.lidar[f"r{ROBOT_NAMES.index(robot_name) + 1}"]
                        if planner.is_narrow_aisle(lidar["left"], lidar["right"]):
                            speed = ROBOT_AISLE_SPEED
                        velocity = direction / distance * speed
                    else:
                        velocity = np.zeros(2)
                    data.ctrl[robot["vx"]] = velocity[0]
                    data.ctrl[robot["vy"]] = velocity[1]

                robots_near_worker = sum(
                    float(np.linalg.norm(position - human_position)) <= 1.2
                    for position in robot_positions.values()
                )
                robot_seconds_near_worker += robots_near_worker * CONTROL_PERIOD
                maximum_robots_near_worker = max(maximum_robots_near_worker, robots_near_worker)

                for position in robot_positions.values():
                    minimum_distance = min(
                        minimum_distance,
                        float(np.linalg.norm(position - human_position)),
                    )

                step_record = {
                    "record_type": "control_step",
                    "run_id": run_id,
                    "allocator": allocator,
                    "seed": seed,
                    "time": float(sim_time),
                    "robots": {
                        name: {
                            "pose": body_pose(data, robot["body_id"]),
                            "mode": modes.get(name),
                            "task": (
                                {
                                    "task_id": task.task_id,
                                    "kind": task.kind,
                                    "stage": task.stage,
                                }
                                if (task := scheduler.task_for(name)) is not None else None
                            ),
                        }
                        for name, robot in robots.items()
                    },
                    "worker_pose": body_pose(data, human_body_id),
                    "worker": {"heading": float(worker_heading), "activity": activity},
                    "activity_label": activity_label,
                    "activity_space_mode": space,
                }
                run_log_file.write(json.dumps(step_record, separators=(",", ":")) + "\n")

                next_control = sim_time + CONTROL_PERIOD
                if sim_time - last_report >= 5.0:
                    last_report = sim_time
                    assigned = ", ".join(
                        f"{name}:{scheduler.task_for(name).task_id + '/' + scheduler.task_for(name).stage if scheduler.task_for(name) else 'idle'}"
                        for name in robots
                    )
                    robot_summary = ", ".join(
                        f"{name[-1]}=({position[0]:.1f},{position[1]:.1f})"
                        for name, position in robot_positions.items()
                    )
                    print(
                        f"t={sim_time:5.1f}s human={snapshot.human_intent} "
                        f"@({human_position[0]:.1f},{human_position[1]:.1f}) "
                        f"deliveries={sum(t.kind == 'DELIVERY' for t in scheduler.completed)} "
                        f"robots=[{robot_summary}] assignments=[{assigned}]"
                    )

            mujoco.mj_step(model, data)
            steps += 1
            if viewer is not None and steps % 10 == 0:
                viewer.sync()
                elapsed = time.perf_counter() - last_viewer_sync
                remaining = 10.0 * model.opt.timestep - elapsed
                if remaining > 0.0:
                    time.sleep(remaining)
                last_viewer_sync = time.perf_counter()

    write_metrics(data.time, scheduler, minimum_distance)
    write_run_summary(
        data.time,
        scheduler,
        label,
        scenario,
        seed,
        robot_seconds_near_worker,
        maximum_robots_near_worker,
        run_log_path,
        false_dispatch_intrusion,
    )


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--duration", type=float, default=60.0, help="simulation duration in seconds")
    parser.add_argument("--viewer", action="store_true", help="show the MuJoCo viewer; default is headless")
    parser.add_argument("--seed", type=int, default=7, help="random seed for perception noise")
    parser.add_argument(
        "--allocator",
        choices=("auction", "nearest", "proposed", "motion"),
        default="auction",
        help="task allocator (default: auction)",
    )
    parser.add_argument(
        "--scenario",
        choices=("scripted", "random", "busy"),
        default="scripted",
        help="scenario generator (default: scripted)",
    )
    parser.add_argument("--budget", choices=("none", "soft"), default="none", help="proxemic budget")
    parser.add_argument("--w2", type=float, default=0.5, help="T1 preemption weight (diagnostic override)")
    parser.add_argument("--w3", type=float, default=5.0, help="T1 crossing weight (diagnostic override)")
    parser.add_argument(
        "--crossing", choices=("binary", "avoidable", "avoidable_length"), default="binary",
        help="post hoc crossing term variant (binary preserves original X)",
    )
    parser.add_argument("--space", choices=("fixed", "activity"), default="fixed")
    parser.add_argument("--trigger", choices=("rule", "fuzzy"), default="rule")
    parser.add_argument("--theta-r", type=float, default=0.6)
    parser.add_argument("--request-interval", type=float, default=40.0)
    parser.add_argument("--final", action="store_true", help="load results/chosen_params.json for reserved final seed runs")
    parser.add_argument("--w1", type=float, default=1.0)
    parser.add_argument("--k", dest="k_h", type=int)
    parser.add_argument("--lambda", dest="budget_lambda", type=float, default=5.0)
    args = parser.parse_args()
    if args.duration <= 0.0:
        parser.error("--duration must be positive")
    if args.final:
        if not 101 <= args.seed <= 200:
            parser.error("--final is reserved for seeds 101-200")
        print("WARNING: running a reserved final-results seed.")
        chosen_path = HERE / "results" / "chosen_params.json"
        if not chosen_path.exists():
            parser.error("--final requires results/chosen_params.json")
        chosen = json.loads(chosen_path.read_text(encoding="utf-8"))
        params = chosen["params"]
        args.allocator = chosen.get("method", args.allocator)
        args.scenario = chosen.get("scenario", args.scenario)
        args.budget = chosen.get("budget", "none")
        args.w1, args.w2, args.w3 = (float(params.get(k, default)) for k, default in
                                     (("w1", 1.0), ("w2", 0.5), ("w3", 5.0)))
        args.k_h = params.get("k")
        args.budget_lambda = float(params.get("lambda", 5.0))
        args.theta_r = float(params.get("theta_r", 0.6))
        args.trigger = params.get("trigger", "rule")
        args.space = params.get("space", "fixed")
        args.crossing = params.get("crossing", "binary")
    run(args.duration, args.viewer, args.seed, args.allocator, args.scenario, args.budget,
        args.w2, args.w3, args.crossing, args.space, args.trigger, args.request_interval, args.theta_r,
        args.w1, args.k_h, args.budget_lambda)


if __name__ == "__main__":
    main()
