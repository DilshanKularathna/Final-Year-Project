"""Run nearest and proposed, each with and without the budget, on the same random scenarios.

    python compare.py 1 11        (seeds 1 to 10)

Intrusion is measured the same way for every method, from the true worker state.
"""
import json
import argparse
import csv
import os
import subprocess
import sys
from concurrent.futures import ThreadPoolExecutor
from math import dist
from pathlib import Path
from statistics import mean, stdev

from social import activity_space, activity_scaled_space, occupancy
from verify_stuck import stretches

HERE = Path(__file__).resolve().parent
METHODS = {"nearest": ("nearest", "none", 0.5, 5.0),
           "proposed": ("proposed", "none", 0.5, 5.0),
           "proposed+budget": ("proposed", "soft", 0.5, 5.0),
           "nearest+budget": ("nearest", "soft", 0.5, 5.0),
           "proposed-avoidable": ("proposed", "none", 0.5, 5.0, "avoidable"),
           "proposed-avoidable+budget": ("proposed", "soft", 0.5, 5.0, "avoidable")}
DURATION = 180


def run(job):
    seed, method = job
    params = METHODS[method]
    allocator, budget, w2, w3 = params[:4]
    crossing = params[4] if len(params) > 4 else "binary"
    out = subprocess.run(
        [sys.executable, "main.py", "--duration", str(DURATION), "--seed", str(seed),
         "--allocator", allocator, "--budget", budget, "--scenario", "random",
         "--w2", str(w2), "--w3", str(w3), "--crossing", crossing],
        cwd=HERE, capture_output=True, text=True,
        env={**os.environ, "SMORPHI_OUTPUT_DIR": str(HERE / "results")})
    if out.returncode:
        raise RuntimeError(out.stderr[-2000:])
    line = next(l for l in out.stdout.splitlines() if l.startswith("Run log written to "))
    rows = [json.loads(l) for l in open(line.split("to ", 1)[1])]
    steps = [r for r in rows if r["record_type"] == "control_step"]
    events = [r for r in rows if r["record_type"] == "task_event"]

    intrusion, closest = 0.0, 9.0
    for s in steps:
        worker = (s["worker_pose"]["x"], s["worker_pose"]["y"])
        zone = (activity_scaled_space(worker, s.get("activity_label", "IDLE"))
                if s.get("activity_space_mode") == "activity" else
                activity_space(worker, s["worker"]["heading"], s["worker"]["activity"]))
        poses = [(r["pose"]["x"], r["pose"]["y"]) for r in s["robots"].values()]
        intrusion += 0.1 * occupancy(poses, zone)
        closest = min(closest, *(dist(p, worker) for p in poses))

    requests = [e for e in events if e["event"] == "task_created" and e["task_kind"] == "HUMAN_HELP"]
    waits = []
    for request in requests:
        done = [e["time"] for e in events
                if e["event"] == "task_completed" and e["task_id"] == request["task_id"]]
        # an unanswered request counts as waiting until the end of the run
        waits.append((done[0] if done else DURATION) - request["time"])

    stall = 0.0
    for name in steps[0]["robots"]:
        samples = []
        for s in steps:
            r = s["robots"][name]
            task = None if r["mode"] in ("worker_wait", "budget_wait") or not r["task"] else r["task"]["task_id"]
            samples.append((s["time"], task, (r["pose"]["x"], r["pose"]["y"])))
        stall = max([stall] + [end - start for start, end, *_ in stretches(samples)])

    return {"seed": seed, "method": method, "wait_s": mean(waits), "intrusion_s": intrusion,
            "deliveries": sum(e["event"] == "task_completed" and e["task_kind"] == "DELIVERY"
                              for e in events),
            "closest_m": closest, "longest_stall_s": stall,
            "responders": [e["robot_id"] for e in events
                           if e["event"] == "task_assigned" and e["task_kind"] == "HUMAN_HELP"]}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("start", nargs="?")
    parser.add_argument("end", nargs="?")
    parser.add_argument("--csv", dest="csv_path")
    parser.add_argument("--method")
    parser.add_argument("--against", default="nearest")
    parser.add_argument("--metric", default="wait_mean_s")
    parser.add_argument("--seeds", default="1-50")
    args = parser.parse_args()
    if args.csv_path:
        a, b = map(int, args.seeds.split("-", 1))
        rows = list(csv.DictReader(open(args.csv_path, newline="", encoding="utf-8")))
        pairing_fields = ("scenario", "budget", "trigger", "space", "crossing",
                          "w1", "w2", "w3", "k", "lambda", "theta_r", "duration", "request_interval")
        by = {}
        candidates = []
        for row in rows:
            seed = int(row["seed"])
            if a <= seed <= b and row["method"] in {args.method, args.against}:
                key = (seed, *(row.get(k, "") for k in pairing_fields))
                by[(key, row["method"])] = row
                if row["method"] == args.method:
                    candidates.append((key, row))
        diffs = [float(row[args.metric]) - float(by[key, args.against][args.metric])
                 for key, row in candidates if (key, args.against) in by
                 and row.get(args.metric) and by[key, args.against].get(args.metric)]
        if not diffs:
            parser.error("No paired rows found for the selected methods, seeds, and metric")
        half = 1.96 * stdev(diffs) / len(diffs) ** 0.5 if len(diffs) > 1 else 0.0
        print(f"{args.method} - {args.against}, {args.metric}, n={len(diffs)}: {mean(diffs):+.3f} +/- {half:.3f} (95% CI)")
        return
    if args.start is None or args.end is None:
        parser.error("provide start/end seeds or --csv")
    seeds = range(int(args.start), int(args.end))
    with ThreadPoolExecutor(os.cpu_count()) as pool:
        results = list(pool.map(run, [(s, m) for s in seeds for m in METHODS]))
    by = {(r["seed"], r["method"]): r for r in results}
    keys = ("wait_s", "intrusion_s", "deliveries")
    print(f"\n{'method':17}" + "".join(f"{k:>13}" for k in keys) + "   closest  worst stall")
    for m in METHODS:
        rows = [by[s, m] for s in seeds]
        print(f"{m:17}" + "".join(f"{mean(r[k] for r in rows):13.2f}" for k in keys)
              + f"{min(r['closest_m'] for r in rows):10.2f}{max(r['longest_stall_s'] for r in rows):13.1f}")
    print("\nPaired difference per seed, mean +/- 95% interval (negative = lower)")
    for a, b in (("proposed", "nearest"), ("proposed+budget", "proposed"), ("proposed+budget", "nearest"),
                 ("nearest+budget", "nearest"), ("proposed-avoidable", "nearest"),
                 ("proposed-avoidable+budget", "nearest+budget")):
        text = []
        for k in keys:
            d = [by[s, a][k] - by[s, b][k] for s in seeds]
            half = 1.96 * stdev(d) / len(d) ** 0.5  # normal approximation
            text.append(f"{k} {mean(d):+.2f} +/- {half:.2f}")
        print(f"  {a} - {b}: " + "; ".join(text))
    changed = sum(by[s, "nearest"]["responders"] != by[s, "proposed"]["responders"] for s in seeds)
    print(f"\nSeeds where the proposed method chose a different responder: {changed}/{len(seeds)}")
    out_dir = HERE / "results"
    out_dir.mkdir(exist_ok=True)
    out = out_dir / f"comparison_seeds_{seeds.start}_{seeds.stop - 1}.json"
    out.write_text(json.dumps(results, indent=1))
    print(f"Per-run values saved to {out.name}")


if __name__ == "__main__":
    main()
