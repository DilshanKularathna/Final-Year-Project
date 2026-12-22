"""Resumable parameter-grid runner. Configuration and outputs are JSON/CSV."""

import argparse
import ast
import csv
import itertools
import json
import os
import hashlib
import subprocess
import sys
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

from social import activity_scaled_space, activity_space, occupancy

HERE = Path(__file__).resolve().parent
FIELDS = ["seed", "method", "scenario", "budget", "trigger", "space", "crossing",
          "w1", "w2", "w3", "k", "lambda", "theta_r", "duration", "request_interval",
          "wait_mean_s", "wait_max_s",
          "trigger_wait_mean_s", "intrusion_robot_s", "max_robots_within_1_2m",
          "deliveries", "near_misses"]
FIELDS.extend(["false_dispatches", "false_dispatch_intrusion_robot_s"])
FIELDS.extend(["close_episodes", "close_robot_s", "min_dist_m", "robot_s_within_1_2m",
               "time_ge2_within_1_2m_s", "over_budget_s"])


def parse_seeds(value):
    if isinstance(value, list):
        return [int(x) for x in value]
    if isinstance(value, int):
        return [value]
    if "-" in str(value):
        a, b = map(int, str(value).split("-", 1))
        return list(range(a, b + 1))
    return [int(value)]


def check_seed_guard(seeds, final=False):
    reserved = [s for s in seeds if 101 <= s <= 200]
    if reserved and not final:
        raise ValueError("Seeds 101-200 are reserved; pass --final to run them.")
    if final and reserved:
        print("WARNING: running reserved final-results seeds 101-200.")


def expand_jobs(config, seeds):
    grid = config.get("grid", {})
    names = list(grid)
    values = [v if isinstance(v, list) else [v] for v in grid.values()]
    jobs = []
    scenarios = config.get("scenarios", ["random"])
    if "settings" in config:
        for seed, scenario, setting, combo in itertools.product(
                seeds, scenarios, config["settings"], itertools.product(*values) if values else [()]):
            job = dict(zip(names, combo))
            job.update(config.get("fixed", {}))
            job.update(setting)
            job.setdefault("scenario", scenario)
            job.update(seed=seed, duration=float(config.get("duration", 180)))
            if job.get("method") != "proposed":
                job.pop("crossing", None)
            jobs.append(job)
        return jobs
    for seed, method, scenario, budget, combo in itertools.product(
            seeds, config.get("methods", ["nearest", "proposed"]),
            scenarios, config.get("budgets", ["none"]),
            itertools.product(*values) if values else [()]):
        job = dict(zip(names, combo))
        job.update(config.get("fixed", {}))
        job.update(seed=seed, method=method, scenario=scenario, budget=budget,
                   duration=float(config.get("duration", 180)))
        if method != "proposed":
            job.pop("crossing", None)
        jobs.append(job)
    return jobs


def apply_final_params(jobs, chosen):
    """Apply selected parameters to proposed jobs while preserving every configured arm."""
    selected = chosen.get("params", {})
    parameters = ("w1", "w2", "w3", "k", "lambda", "theta_r")
    for job in jobs:
        if job.get("method") == "proposed":
            for name in parameters:
                if name in selected:
                    job[name] = selected[name]
    return jobs


def job_key(row):
    return tuple(str(row.get(field, "")) for field in FIELDS[:15])


def completed_keys(path):
    if not path.exists():
        return set()
    with path.open(newline="", encoding="utf-8") as f:
        return {job_key(row) for row in csv.DictReader(f)}


def _run_job(job):
    signature = hashlib.sha256(json.dumps(job, sort_keys=True, default=str).encode()).hexdigest()[:12]
    output_dir = HERE / "results" / "sweep_runs" / f"seed{job['seed']}_{signature}"
    cmd = [sys.executable, str(HERE / "main.py"), "--duration", str(job["duration"]),
           "--seed", str(job["seed"]), "--allocator", job["method"],
           "--scenario", job["scenario"], "--budget", job["budget"],
           "--trigger", str(job.get("trigger", "rule")), "--space", str(job.get("space", "fixed")),
           "--crossing", str(job.get("crossing", "binary")), "--w1", str(job.get("w1", 1.0)),
           "--w2", str(job.get("w2", 0.5)), "--w3", str(job.get("w3", 5.0)),
           "--theta-r", str(job.get("theta_r", 0.6)), "--request-interval", str(job.get("request_interval", 40))]
    if job.get("k") is not None:
        cmd.extend(["--k", str(job["k"])])
    if job.get("lambda") is not None:
        cmd.extend(["--lambda", str(job["lambda"])])
    env = {**os.environ, "SMORPHI_OUTPUT_DIR": str(output_dir)}
    out = subprocess.run(cmd, cwd=HERE, capture_output=True, text=True, env=env)
    if out.returncode:
        raise RuntimeError(f"seed={job['seed']} method={job['method']}: {out.stderr[-2000:]}")
    summary_line = next((line for line in out.stdout.splitlines() if line.startswith("{'allocator':")), "{}")
    summary = ast.literal_eval(summary_line)
    line = next(line for line in out.stdout.splitlines() if line.startswith("Run log written to "))
    log_path = Path(line.split("to ", 1)[1])
    events = [json.loads(line) for line in log_path.read_text(encoding="utf-8").splitlines()]
    created = {e["task_id"]: e for e in events if e.get("event") == "task_created"}
    completed = {e["task_id"]: e["time"] for e in events if e.get("event") == "task_completed"}
    true_wait, trigger_wait = [], []
    for task_id, e in created.items():
        if e.get("task_kind") != "HUMAN_HELP" or e.get("false_dispatch"):
            continue
        onset = e.get("true_onset", e["time"])
        arrival = completed.get(task_id, job["duration"])
        true_wait.append(arrival - onset)
        trigger_wait.append(arrival - e["time"])
    steps = [e for e in events if e.get("record_type") == "control_step"]
    intrusion = 0.0
    max_near = near_misses = 0
    close_prev = False
    close_episodes = 0
    min_dist = float("inf")
    near_steps = ge2_steps = over_steps = 0
    k_budget = int(float(job.get("k") or 1))
    for s in steps:
        worker = (s["worker_pose"]["x"], s["worker_pose"]["y"])
        zone = (activity_scaled_space(worker, s.get("activity_label", "IDLE"))
                if s.get("activity_space_mode") == "activity" else
                activity_space(worker, s["worker"]["heading"], s["worker"]["activity"]))
        poses = [(r["pose"]["x"], r["pose"]["y"]) for r in s["robots"].values()]
        intrusion += 0.1 * occupancy(poses, zone)
        near = sum(np.linalg.norm(np.asarray(p) - worker) <= 1.2 for p in poses)
        max_near = max(max_near, near)
        near_misses += sum(np.linalg.norm(np.asarray(p) - worker) < 0.4 for p in poses)
        dists = [float(np.linalg.norm(np.asarray(p) - worker)) for p in poses]
        if dists:
            min_dist = min(min_dist, min(dists))
        close_now = any(d < 0.4 for d in dists)
        if close_now and not close_prev:
            close_episodes += 1
        close_prev = close_now
        n12 = sum(d <= 1.2 for d in dists)
        near_steps += n12
        ge2_steps += int(n12 >= 2)
        over_steps += int(occupancy(poses, zone) > k_budget)
    deliveries = sum(e.get("event") == "task_completed" and e.get("task_kind") == "DELIVERY" for e in events)
    return {**{f: job.get(f, "") for f in FIELDS[:15]},
            "wait_mean_s": float(np.mean(true_wait)) if true_wait else "",
            "wait_max_s": max(true_wait) if true_wait else "",
            "trigger_wait_mean_s": float(np.mean(trigger_wait)) if trigger_wait else "",
            "intrusion_robot_s": intrusion, "max_robots_within_1_2m": max_near,
            "deliveries": deliveries, "near_misses": near_misses,
            "false_dispatches": summary.get("false_dispatches", 0),
            "false_dispatch_intrusion_robot_s": summary.get("false_dispatch_intrusion_robot_seconds", 0.0),
            "close_episodes": close_episodes, "close_robot_s": 0.1 * near_misses,
            "min_dist_m": (min_dist if min_dist != float("inf") else ""),
            "robot_s_within_1_2m": 0.1 * near_steps,
            "time_ge2_within_1_2m_s": 0.1 * ge2_steps, "over_budget_s": 0.1 * over_steps}


def run(config_path, seeds_arg=None, final=False):
    config = json.loads(Path(config_path).read_text(encoding="utf-8"))
    seeds = parse_seeds(seeds_arg if seeds_arg is not None else config.get("seeds", "1-50"))
    check_seed_guard(seeds, final)
    if final:
        chosen_path = HERE / "results" / "chosen_params.json"
        if not chosen_path.exists():
            raise FileNotFoundError("--final requires results/chosen_params.json")
        chosen = json.loads(chosen_path.read_text(encoding="utf-8"))
        config["_chosen_params"] = chosen
    out_path = Path(config.get("output_csv", "results/sweep.csv"))
    if not out_path.is_absolute():
        out_path = HERE / out_path
    out_path.parent.mkdir(parents=True, exist_ok=True)
    jobs = expand_jobs(config, seeds)
    if final:
        jobs = apply_final_params(jobs, config["_chosen_params"])
    done = completed_keys(out_path)
    jobs = [job for job in jobs if job_key(job) not in done]
    if not jobs:
        print("All configured runs already exist in the CSV.")
        return
    with ProcessPoolExecutor(max_workers=config.get("workers")) as pool:
        rows = list(pool.map(_run_job, jobs))
    exists = out_path.exists() and out_path.stat().st_size > 0
    with out_path.open("a", newline="", encoding="utf-8") as f:
        writer = csv.DictWriter(f, fieldnames=FIELDS)
        if not exists:
            writer.writeheader()
        writer.writerows(rows)
    print(f"Completed {len(rows)} runs; appended to {out_path}")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", required=True)
    parser.add_argument("--seeds", help="range like 1-50; overrides config")
    parser.add_argument("--final", action="store_true")
    args = parser.parse_args()
    try:
        run(args.config, args.seeds, args.final)
    except (ValueError, FileNotFoundError) as exc:
        parser.error(str(exc))


if __name__ == "__main__":
    main()
