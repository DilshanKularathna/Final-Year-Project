"""Independent stuck check. Run from smorphi_sim/:  python verify_stuck.py

Stuck = same task for over 10 s while staying within 0.2 m of where that
stretch began. Reads the newest random-scenario log per seed and allocator.
"""
import json
import re
from math import dist
from pathlib import Path


def stretches(samples, limit_s=10.0, radius=0.2):
    """samples: [(time, task_id or None, (x, y))]. Returns [(start, end, task, pos)]."""
    found, anchor = [], None
    last = None
    for t, task, pos in samples:
        if anchor and (task != anchor[1] or dist(pos, anchor[2]) > radius):
            if anchor[1] is not None and last - anchor[0] > limit_s:
                found.append((anchor[0], last, anchor[1], anchor[2]))
            anchor = None
        if anchor is None:
            anchor = (t, task, pos)
        last = t
    if anchor and anchor[1] is not None and last - anchor[0] > limit_s:
        found.append((anchor[0], last, anchor[1], anchor[2]))
    return found


def read(path):
    robots = {}
    for line in path.open():
        rec = json.loads(line)
        if rec.get("record_type") != "control_step":
            continue
        for name, r in rec["robots"].items():
            task = r.get("task")
            robots.setdefault(name, []).append(
                (rec["time"], task["task_id"] if task else None,
                 (r["pose"]["x"], r["pose"]["y"])))
    return robots


def main():
    newest = {}
    for p in sorted(Path("run_logs").glob("run_random_*.jsonl"), key=lambda p: p.stat().st_mtime):
        m = re.match(r"run_random_(\w+?)_seed(\d+)_", p.name)
        if m:
            newest[(int(m.group(2)), m.group(1))] = p
    bad = {}
    for (seed, alloc), path in sorted(newest.items()):
        if seed > 10:
            continue
        for name, samples in read(path).items():
            for start, end, task, pos in stretches(samples):
                bad.setdefault((seed, alloc), path.name)
                print(f"seed {seed:2} {alloc:8} {name}: {end - start:5.1f}s "
                      f"from t={start:.1f} task={task} at ({pos[0]:.2f}, {pos[1]:.2f})")
    checked = sum(seed <= 10 for seed, _ in newest)
    print(f"\nRuns checked: {checked}. Runs with a stuck robot: {len(bad)}")


if __name__ == "__main__":
    main()
