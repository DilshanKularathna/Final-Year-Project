#!/usr/bin/env python3
"""Check Stage 0 metrics from run logs and write STAGE0_REPORT.md."""

import csv
import json
import sys
from pathlib import Path
from collections import defaultdict
import numpy as np
from datetime import datetime

RUN_LOG_DIR = Path(__file__).parent / "run_logs"
ALLOCATOR_RESULTS = Path(__file__).parent / "allocator_results.csv"
SOURCE_FILES = ["main.py", "random_scenario.py", "scheduler.py", "planner.py"]
CONTROL_PERIOD = 0.1
REPORT_PATH = Path(__file__).parent / "STAGE0_REPORT.md"


def get_source_mtimes():
    """Get last-modified times of source files."""
    mtimes = {}
    for fname in SOURCE_FILES:
        fpath = Path(__file__).parent / fname
        if fpath.exists():
            mtimes[fname] = datetime.fromtimestamp(fpath.stat().st_mtime)
        else:
            mtimes[fname] = None
    return mtimes


def find_latest_logs(seeds, allocators, source_mtimes):
    """Return dict {(seed, allocator): log_path} for newest 180s random-scenario log per combo.
    Reject logs older than the newest source file."""
    logs = defaultdict(list)
    newest_source = max([mt for mt in source_mtimes.values() if mt is not None], default=None)
    
    for log_path in RUN_LOG_DIR.glob("run_*.jsonl"):
        parts = log_path.stem.split("_")
        if len(parts) < 5:
            continue
        scenario = parts[1]
        allocator = parts[2]
        seed_str = parts[3].replace("seed", "")
        try:
            seed = int(seed_str)
        except ValueError:
            continue
        if seed not in seeds or allocator not in allocators:
            continue
        
        # Verify it's a random scenario with ~180s duration
        try:
            with log_path.open() as f:
                first = json.loads(f.readline())
                spec = first.get("spec")
                if spec is None:
                    continue
                last_time = 0.0
                for line in f:
                    rec = json.loads(line)
                    if rec.get("record_type") == "control_step":
                        last_time = rec["time"]
                if abs(last_time - 180.0) > 1.0:
                    continue
        except Exception:
            continue
        
        # Reject logs older than newest source file
        log_mtime = datetime.fromtimestamp(log_path.stat().st_mtime)
        if newest_source and log_mtime < newest_source:
            continue
            
        logs[(seed, allocator)].append(log_path)

    result = {}
    for key, paths in logs.items():
        result[key] = max(paths, key=lambda p: p.stat().st_mtime)
    return result


def parse_log(log_path):
    """Parse a run log, return step records and events."""
    steps = []
    events = []
    scenario_spec = None
    with log_path.open() as f:
        for line in f:
            if not line.strip():
                continue
            rec = json.loads(line)
            if rec.get("record_type") == "scenario_spec":
                scenario_spec = rec.get("spec")
            elif rec.get("record_type") == "control_step":
                steps.append(rec)
            elif rec.get("record_type") in ("task_event", "planner_event", "recovery_event"):
                events.append(rec)
    return steps, events, scenario_spec


def load_allocator_results():
    """Load allocator_results.csv for verification."""
    results = {}
    if ALLOCATOR_RESULTS.exists():
        with ALLOCATOR_RESULTS.open() as f:
            reader = csv.DictReader(f)
            for row in reader:
                key = (row["allocator"], row["scenario"], int(row["seed"]))
                results[key] = row
    return results


def analyze_run(log_path, steps, events, allocator_results):
    """Compute all requested metrics for one run."""
    min_dist = float("inf")
    time_below_05 = 0.0
    time_below_092 = 0.0
    time_below_05_stand = 0.0
    time_below_05_walk = 0.0
    time_below_092_stand = 0.0
    time_below_092_walk = 0.0

    robot_stuck_windows = {}
    stuck_flags = []

    help_requests = []
    for ev in events:
        if ev.get("event") == "task_created" and ev.get("task_kind") == "HUMAN_HELP":
            help_requests.append({
                "time": ev["time"],
                "task_id": ev["task_id"],
            })

    request_intervals = []
    for i, req in enumerate(help_requests):
        req_time = req["time"]
        next_req_time = help_requests[i + 1]["time"] if i + 1 < len(help_requests) else steps[-1]["time"] if steps else req_time

        busy_count = 0
        step_before = None
        for step in steps:
            if step["time"] <= req_time:
                step_before = step
            else:
                break
        if step_before:
            for name, robot_info in step_before["robots"].items():
                if robot_info.get("task") is not None:
                    busy_count += 1

        assigned_robot = None
        for ev in events:
            if ev.get("event") == "task_assigned" and ev.get("task_id") == req["task_id"]:
                assigned_robot = ev.get("robot_id")
                break

        other_within_12 = False
        for step in steps:
            if req_time <= step["time"] <= next_req_time:
                worker_pos = np.array([step["worker_pose"]["x"], step["worker_pose"]["y"]])
                for name, robot_info in step["robots"].items():
                    if name == assigned_robot:
                        continue
                    robot_pos = np.array([robot_info["pose"]["x"], robot_info["pose"]["y"]])
                    if np.linalg.norm(robot_pos - worker_pos) <= 1.2:
                        other_within_12 = True
                        break
                if other_within_12:
                    break

        request_intervals.append({
            "request_time": req_time,
            "busy_count": busy_count,
            "other_within_12m": other_within_12,
            "assigned_robot": assigned_robot,
        })

    prev_worker_pos = None
    for step in steps:
        sim_time = step["time"]
        worker_pos = np.array([step["worker_pose"]["x"], step["worker_pose"]["y"]])
        
        is_walking = False
        if prev_worker_pos is not None:
            worker_speed = np.linalg.norm(worker_pos - prev_worker_pos) / CONTROL_PERIOD
            is_walking = worker_speed > 0.12
        prev_worker_pos = worker_pos

        for name, robot_info in step["robots"].items():
            robot_pos = np.array([robot_info["pose"]["x"], robot_info["pose"]["y"]])
            dist = np.linalg.norm(robot_pos - worker_pos)
            min_dist = min(min_dist, dist)

            if dist < 0.5:
                time_below_05 += CONTROL_PERIOD
                if is_walking:
                    time_below_05_walk += CONTROL_PERIOD
                else:
                    time_below_05_stand += CONTROL_PERIOD
            if dist < 0.92:
                time_below_092 += CONTROL_PERIOD
                if is_walking:
                    time_below_092_walk += CONTROL_PERIOD
                else:
                    time_below_092_stand += CONTROL_PERIOD

            task = robot_info.get("task")
            if task is not None:
                task_id = task["task_id"]
                window = robot_stuck_windows.get(name)
                if window is None or window["task_id"] != task_id:
                    robot_stuck_windows[name] = {
                        "task_id": task_id,
                        "window_start_time": sim_time,
                        "window_start_pos": robot_pos.copy(),
                        "max_disp": 0.0,
                    }
                else:
                    disp = np.linalg.norm(robot_pos - window["window_start_pos"])
                    window["max_disp"] = max(window["max_disp"], disp)
                    if sim_time - window["window_start_time"] >= 10.0 and window["max_disp"] <= 0.2:
                        stuck_flags.append({
                            "robot": name,
                            "task": task_id,
                            "start_time": window["window_start_time"],
                            "duration": sim_time - window["window_start_time"],
                            "max_disp": window["max_disp"],
                        })
            else:
                if name in robot_stuck_windows:
                    del robot_stuck_windows[name]

    help_completed = 0
    wait_times = []
    deliveries = 0
    for ev in events:
        if ev.get("event") == "task_completed":
            if ev.get("task_kind") == "HUMAN_HELP":
                help_completed += 1
            elif ev.get("task_kind") == "DELIVERY":
                deliveries += 1

    for ev in events:
        if ev.get("event") == "task_completed" and ev.get("task_kind") == "HUMAN_HELP":
            created_time = None
            for ev2 in events:
                if ev2.get("event") == "task_created" and ev2.get("task_id") == ev.get("task_id"):
                    created_time = ev2["time"]
                    break
            if created_time is not None:
                wait_times.append(ev["time"] - created_time)

    mean_wait = np.mean(wait_times) if wait_times else 0.0

    log_name = log_path.name
    parts = log_name.replace(".jsonl", "").split("_")
    scenario = parts[1]
    allocator = parts[2]
    seed = int(parts[3].replace("seed", ""))
    csv_key = (allocator, scenario, seed)
    csv_match = None
    csv_deliveries = None
    csv_mean_wait = None
    if csv_key in allocator_results:
        csv_row = allocator_results[csv_key]
        csv_deliveries = int(csv_row.get("deliveries_completed", 0) or 0)
        csv_mean_wait = float(csv_row.get("mean_help_wait_seconds", 0) or 0)
        csv_match = (deliveries == csv_deliveries and abs(mean_wait - csv_mean_wait) < 0.01)

    return {
        "log_file": log_path.name,
        "log_mtime": datetime.fromtimestamp(log_path.stat().st_mtime),
        "min_distance_m": round(min_dist, 3),
        "time_below_05_s": round(time_below_05, 1),
        "time_below_05_stand_s": round(time_below_05_stand, 1),
        "time_below_05_walk_s": round(time_below_05_walk, 1),
        "time_below_092_s": round(time_below_092, 1),
        "time_below_092_stand_s": round(time_below_092_stand, 1),
        "time_below_092_walk_s": round(time_below_092_walk, 1),
        "stuck_flags": stuck_flags,
        "request_intervals": request_intervals,
        "help_completed": help_completed,
        "mean_wait_s": round(mean_wait, 3),
        "deliveries": deliveries,
        "csv_deliveries": csv_deliveries,
        "csv_mean_wait": csv_mean_wait,
        "csv_match": csv_match,
        "steps": steps,
        "events": events,
        "scenario_spec": parse_log(log_path)[2],
    }


def get_stuck_robot_details(result, steps, events):
    """Get detailed info for each unique stuck robot."""
    details = []
    seen = set()
    for sf in result["stuck_flags"]:
        key = (sf["robot"], sf["task"])
        if key in seen:
            continue
        seen.add(key)
        
        robot = sf["robot"]
        task_id = sf["task"]
        start_time = sf["start_time"]
        duration = sf["duration"]
        max_disp = sf["max_disp"]
        
        # Find goal for this task
        goal = None
        for ev in events:
            if ev.get("event") == "task_assigned" and ev.get("task_id") == task_id and ev.get("robot_id") == robot:
                # Need to find the task's goal from scenario_spec or task_created
                break
        
        # Get position during stuck window (at start_time)
        stuck_pos = None
        for step in steps:
            if abs(step["time"] - start_time) < 0.15:
                stuck_pos = [step["robots"][robot]["pose"]["x"], step["robots"][robot]["pose"]["y"]]
                break
        
        # Get goal from scenario_spec deliveries
        goal = None
        spec = parse_log(Path(__file__).parent / "run_logs" / result["log_file"])[2]
        if spec and "deliveries" in spec:
            for d in spec["deliveries"]:
                if d["task_id"] == task_id:
                    goal = d["delivery"]
                    break
        
        # Find planner/recovery events for this robot during stuck window
        stuck_events = []
        for ev in events:
            if ev.get("robot_id") == robot and ev.get("task_id") == task_id:
                if start_time <= ev.get("time", 0) <= start_time + duration + 1.0:
                    stuck_events.append(ev)
        
        # For each other robot and worker, compute distance to goal during stuck window
        distances_to_goal = {}
        if goal:
            goal_arr = np.array(goal)
            for step in steps:
                if start_time <= step["time"] <= start_time + duration:
                    for name, r in step["robots"].items():
                        if name != robot:
                            rp = np.array([r["pose"]["x"], r["pose"]["y"]])
                            d = np.linalg.norm(rp - goal_arr)
                            if name not in distances_to_goal:
                                distances_to_goal[name] = []
                            distances_to_goal[name].append(d)
                    # Worker
                    wp = np.array([step["worker_pose"]["x"], step["worker_pose"]["y"]])
                    d = np.linalg.norm(wp - goal_arr)
                    if "worker" not in distances_to_goal:
                        distances_to_goal["worker"] = []
                    distances_to_goal["worker"].append(d)
        
        # Summarize distances
        dist_summary = {}
        for name, dists in distances_to_goal.items():
            if dists:
                dist_summary[name] = {"min": round(min(dists), 3), "max": round(max(dists), 3), "mean": round(np.mean(dists), 3)}
        
        details.append({
            "robot": robot,
            "task": task_id,
            "start_time": round(start_time, 1),
            "duration": round(duration, 1),
            "max_disp": round(max_disp, 3),
            "stuck_position": [round(x, 3) for x in stuck_pos] if stuck_pos else None,
            "goal": [round(x, 3) for x in goal] if goal else None,
            "events": [{"time": round(ev["time"], 1), "event": ev["event"], "details": {k: v for k, v in ev.items() if k not in ["run_id", "allocator", "seed"]}} for ev in stuck_events],
            "distances_to_goal": dist_summary,
        })
    return details


def write_report(source_mtimes, all_results):
    """Write STAGE0_REPORT.md."""
    lines = []
    lines.append("# Stage 0 Verification Report")
    lines.append(f"Generated: {datetime.now().isoformat()}")
    lines.append("")
    
    # Source file mtimes
    lines.append("## Source File Last-Modified Times")
    lines.append("")
    lines.append("| File | Last Modified |")
    lines.append("|------|---------------|")
    for fname in SOURCE_FILES:
        mt = source_mtimes.get(fname)
        lines.append(f"| {fname} | {mt.isoformat() if mt else 'NOT FOUND'} |")
    lines.append("")
    
    # Log files used
    lines.append("## Log Files Used (newest per seed/allocator, post-dating sources)")
    lines.append("")
    lines.append("| Seed | Allocator | Log File | Log Modified | Duration |")
    lines.append("|------|-----------|----------|--------------|----------|")
    for seed, allocator, result in all_results:
        lines.append(f"| {seed} | {allocator} | {result['log_file']} | {result['log_mtime'].isoformat()} | 180s |")
    lines.append("")
    
    # Per-run table
    lines.append("## Per-Run Metrics")
    lines.append("")
    lines.append("| Seed | Alloc | Min Dist (m) | Time <0.5m (s) | Time <0.92m (s) | Stuck Robots | Help Done | Mean Wait (s) | Deliveries | CSV Match |")
    lines.append("|------|-------|--------------|----------------|-----------------|--------------|-----------|---------------|------------|-----------|")
    for seed, allocator, result in all_results:
        stuck_str = "YES" if result["stuck_flags"] else "NO"
        csv_str = "YES" if result["csv_match"] else "NO"
        lines.append(f"| {seed} | {allocator} | {result['min_distance_m']} | {result['time_below_05_s']} | {result['time_below_092_s']} | {stuck_str} | {result['help_completed']} | {result['mean_wait_s']} | {result['deliveries']} | {csv_str} |")
    lines.append("")
    
    # Totals per allocator
    lines.append("## Totals Per Allocator (seeds 1-10, 30 intervals each)")
    lines.append("")
    for alloc in ["auction", "nearest"]:
        runs = [(s, r) for s, a, r in all_results if a == alloc]
        other_near_total = sum(sum(1 for ri in r["request_intervals"] if ri["other_within_12m"]) for s, r in runs)
        stuck_count = sum(1 for s, r in runs if r["stuck_flags"])
        below_05 = sum(1 for s, r in runs if r["time_below_05_s"] > 0)
        lines.append(f"- **{alloc}**: other_within_1.2m = {other_near_total}/30 intervals, stuck runs = {stuck_count}/10, time<0.5m runs = {below_05}/10")
    lines.append("")
    
    # Raw robot tasks before first request in seed 1 auction
    lines.append("## Robot Tasks Before First Help Request (Seed 1, Auction)")
    lines.append("")
    seed1_auction = None
    for seed, allocator, result in all_results:
        if seed == 1 and allocator == "auction":
            seed1_auction = result
            break
    if seed1_auction:
        steps = seed1_auction["steps"]
        events = seed1_auction["events"]
        first_req_time = None
        for ev in events:
            if ev.get("event") == "task_created" and ev.get("task_kind") == "HUMAN_HELP":
                first_req_time = ev["time"]
                break
        if first_req_time:
            step_before = None
            for step in steps:
                if step["time"] <= first_req_time:
                    step_before = step
                else:
                    break
            if step_before:
                lines.append(f"First help request at t={first_req_time:.1f}s. Last control step before: t={step_before['time']:.3f}s")
                lines.append("")
                lines.append("| Robot | Task ID | Task Kind | Task Stage |")
                lines.append("|-------|---------|-----------|------------|")
                for name, robot_info in step_before["robots"].items():
                    task = robot_info.get("task")
                    if task:
                        lines.append(f"| {name} | {task['task_id']} | {task['kind']} | {task['stage']} |")
                    else:
                        lines.append(f"| {name} | idle | - | - |")
                lines.append("")
    
    # Stuck robot details
    lines.append("## Stuck Robot Details")
    lines.append("")
    for seed, allocator, result in all_results:
        if result["stuck_flags"]:
            details = get_stuck_robot_details(result, result["steps"], result["events"])
            for d in details:
                lines.append(f"### Seed {seed} {allocator}: {d['robot']} on {d['task']}")
                lines.append("")
                lines.append(f"- **Stuck window**: t={d['start_time']}s for {d['duration']}s (max displacement {d['max_disp']}m)")
                lines.append(f"- **Stuck position**: {d['stuck_position']}")
                lines.append(f"- **Task goal**: {d['goal']}")
                lines.append(f"- **Events during stuck window**:")
                for ev in d["events"]:
                    lines.append(f"  - t={ev['time']}s: {ev['event']} {ev['details']}")
                lines.append(f"- **Distances to goal during stuck window**:")
                for name, dists in d["distances_to_goal"].items():
                    lines.append(f"  - {name}: min={dists['min']}m, max={dists['max']}m, mean={dists['mean']}m")
                lines.append("")
    
    # Targets summary
    lines.append("## Stage 0 Targets Summary")
    lines.append("")
    lines.append("| Seed | Alloc | <0.5m | Stuck>10s | Busy>=2@>50% | Other@1.2m>50% | CSV Match |")
    lines.append("|------|-------|-------|-----------|--------------|----------------|-----------|")
    for seed, allocator, result in all_results:
        no_below_05 = result["time_below_05_s"] == 0.0
        no_stuck = len(result["stuck_flags"]) == 0
        if result["request_intervals"]:
            busy_ge2 = sum(1 for ri in result["request_intervals"] if ri["busy_count"] >= 2)
            busy_target = busy_ge2 > len(result["request_intervals"]) / 2
            other_near = sum(1 for ri in result["request_intervals"] if ri["other_within_12m"])
            other_target = other_near > len(result["request_intervals"]) / 2
        else:
            busy_target = False
            other_target = False
        csv_match = result["csv_match"]
        lines.append(f"| {seed} | {allocator} | {'PASS' if no_below_05 else 'FAIL'} | {'PASS' if no_stuck else 'FAIL'} | {'PASS' if busy_target else 'FAIL'} | {'PASS' if other_target else 'FAIL'} | {'PASS' if csv_match else 'FAIL'} |")
    lines.append("")
    
    all_pass = all(
        r["time_below_05_s"] == 0.0 and
        len(r["stuck_flags"]) == 0 and
        (sum(1 for ri in r["request_intervals"] if ri["busy_count"] >= 2) > len(r["request_intervals"]) / 2 if r["request_intervals"] else False) and
        (sum(1 for ri in r["request_intervals"] if ri["other_within_12m"]) > len(r["request_intervals"]) / 2 if r["request_intervals"] else False) and
        r["csv_match"]
        for _, _, r in all_results
    )
    lines.append(f"**OVERALL: {'ALL PASS' if all_pass else 'SOME FAIL'}**")
    
    REPORT_PATH.write_text("\n".join(lines))
    print(f"Report written to {REPORT_PATH}")


def test_stuck_detection():
    """Test stuck detection logic on made-up data."""
    print("\n=== STUCK DETECTION TEST ===")
    
    steps = []
    for t in np.arange(0, 15.1, 0.1):
        steps.append({
            "time": t,
            "worker_pose": {"x": 0.0, "y": 0.0},
            "robots": {
                "r1_single": {
                    "pose": {"x": 1.0, "y": 1.0},
                    "task": {"task_id": "task_A", "kind": "DELIVERY", "stage": "pickup"}
                }
            }
        })
    
    robot_stuck_windows = {}
    stuck_flags = []
    for step in steps:
        sim_time = step["time"]
        robot_info = step["robots"]["r1_single"]
        robot_pos = np.array([robot_info["pose"]["x"], robot_info["pose"]["y"]])
        task = robot_info.get("task")
        if task is not None:
            task_id = task["task_id"]
            window = robot_stuck_windows.get("r1_single")
            if window is None or window["task_id"] != task_id:
                robot_stuck_windows["r1_single"] = {
                    "task_id": task_id,
                    "window_start_time": sim_time,
                    "window_start_pos": robot_pos.copy(),
                    "max_disp": 0.0,
                }
            else:
                disp = np.linalg.norm(robot_pos - window["window_start_pos"])
                window["max_disp"] = max(window["max_disp"], disp)
                if sim_time - window["window_start_time"] >= 10.0 and window["max_disp"] <= 0.2:
                    stuck_flags.append({
                        "robot": "r1_single",
                        "task": task_id,
                        "start_time": window["window_start_time"],
                        "duration": sim_time - window["window_start_time"],
                        "max_disp": window["max_disp"],
                    })
    
    print(f"Test 1 (still robot 15s): {'FLAGGED' if stuck_flags else 'NOT FLAGGED'}")
    assert stuck_flags, "Still robot should be flagged"
    
    steps = []
    for t in np.arange(0, 15.1, 0.1):
        x = 1.0 + 0.2 * t
        steps.append({
            "time": t,
            "worker_pose": {"x": 0.0, "y": 0.0},
            "robots": {
                "r1_single": {
                    "pose": {"x": x, "y": 1.0},
                    "task": {"task_id": "task_B", "kind": "DELIVERY", "stage": "pickup"}
                }
            }
        })
    
    robot_stuck_windows = {}
    stuck_flags = []
    for step in steps:
        sim_time = step["time"]
        robot_info = step["robots"]["r1_single"]
        robot_pos = np.array([robot_info["pose"]["x"], robot_info["pose"]["y"]])
        task = robot_info.get("task")
        if task is not None:
            task_id = task["task_id"]
            window = robot_stuck_windows.get("r1_single")
            if window is None or window["task_id"] != task_id:
                robot_stuck_windows["r1_single"] = {
                    "task_id": task_id,
                    "window_start_time": sim_time,
                    "window_start_pos": robot_pos.copy(),
                    "max_disp": 0.0,
                }
            else:
                disp = np.linalg.norm(robot_pos - window["window_start_pos"])
                window["max_disp"] = max(window["max_disp"], disp)
                if sim_time - window["window_start_time"] >= 10.0 and window["max_disp"] <= 0.2:
                    stuck_flags.append({
                        "robot": "r1_single",
                        "task": task_id,
                        "start_time": window["window_start_time"],
                        "duration": sim_time - window["window_start_time"],
                        "max_disp": window["max_disp"],
                    })
    
    print(f"Test 2 (0.2 m/s robot 15s): {'FLAGGED' if stuck_flags else 'NOT FLAGGED'}")
    assert not stuck_flags, "Moving robot should NOT be flagged"
    
    print("Stuck detection tests PASSED")


def main():
    test_stuck_detection()
    
    seeds = list(range(1, 11))
    allocators = ["auction", "nearest"]

    source_mtimes = get_source_mtimes()
    latest_logs = find_latest_logs(seeds, allocators, source_mtimes)
    allocator_results = load_allocator_results()

    all_results = []
    for seed in seeds:
        for allocator in allocators:
            key = (seed, allocator)
            if key not in latest_logs:
                print(f"Seed {seed} {allocator}: NO LOG FOUND")
                continue
            log_path = latest_logs[key]
            steps, events, _ = parse_log(log_path)
            if not steps:
                print(f"Seed {seed} {allocator}: NO STEPS IN LOG")
                continue
            result = analyze_run(log_path, steps, events, allocator_results)
            all_results.append((seed, allocator, result))

    # Print summary to console
    for seed, allocator, result in all_results:
        print(f"\n=== Seed {seed} {allocator} ({result['log_file']}) ===")
        print(f"Min robot-worker distance: {result['min_distance_m']} m")
        print(f"Time < 0.5 m: {result['time_below_05_s']} s (stand: {result['time_below_05_stand_s']}, walk: {result['time_below_05_walk_s']})")
        print(f"Time < 0.92 m: {result['time_below_092_s']} s (stand: {result['time_below_092_stand_s']}, walk: {result['time_below_092_walk_s']})")
        if result["stuck_flags"]:
            for sf in result["stuck_flags"]:
                print(f"  STUCK: {sf['robot']} task={sf['task']} duration={sf['duration']:.1f}s max_disp={sf['max_disp']:.3f}m")
        else:
            print(f"  No stuck robots (10s, <=0.2m displacement)")
        print(f"Help requests: {len(result['request_intervals'])}")
        for ri in result["request_intervals"]:
            print(f"  Req@{ri['request_time']:.1f}s: busy_robots={ri['busy_count']}, other_within_1.2m={ri['other_within_12m']}, assigned={ri['assigned_robot']}")
        csv_str = " MATCH" if result["csv_match"] else f" MISMATCH (csv: deliveries={result['csv_deliveries']}, wait={result['csv_mean_wait']})"
        print(f"Help completed: {result['help_completed']}, Mean wait: {result['mean_wait_s']} s, Deliveries: {result['deliveries']}{csv_str}")

    write_report(source_mtimes, all_results)


if __name__ == "__main__":
    main()