"""Why does the fuzzy trigger have longer true waits? Run: py -3.13 diag_fuzzy.py 1 2 3 4 5 6"""
import json, subprocess, sys
from pathlib import Path
from statistics import mean, median

LOGS = Path("run_logs")
DURATION = 180.0


def run(seed, trigger):
    before = set(LOGS.glob("*.jsonl"))
    cmd = [sys.executable, "main.py", "--duration", str(int(DURATION)), "--seed", str(seed),
           "--allocator", "nearest", "--trigger", trigger, "--scenario", "busy"]
    subprocess.run(cmd, stdout=subprocess.DEVNULL, check=True)
    new = set(LOGS.glob("*.jsonl")) - before
    return max(new, key=lambda p: p.stat().st_mtime)


def analyse(path):
    tasks, kinds = {}, {}
    with open(path) as f:
        for line in f:
            if '"record_type":"task_event"' not in line:
                continue
            e = json.loads(line)
            kinds[e["event"]] = kinds.get(e["event"], 0) + 1
            if e.get("task_kind") != "HUMAN_HELP":
                continue
            t = tasks.setdefault(e["task_id"], {"assigned": []})
            if e["event"] == "task_created":
                t["created"] = e["time"]
                t["onset"] = e.get("true_onset")
                t["false"] = bool(e.get("false_dispatch"))
            elif e["event"] == "task_assigned":
                t["assigned"].append(e["time"])
            elif e["event"] == "task_completed":
                t["done"] = e["time"]
    return tasks, kinds


def summarise(trigger, seeds):
    true_rows, false_dur, kinds_tot = [], [], {}
    for s in seeds:
        tasks, kinds = analyse(run(s, trigger))
        for k, v in kinds.items():
            kinds_tot[k] = kinds_tot.get(k, 0) + v
        for t in tasks.values():
            if "created" not in t:
                continue
            done = t.get("done", DURATION)
            first = t["assigned"][0] if t["assigned"] else DURATION
            if t["false"]:
                false_dur.append(done - t["created"])
            elif t.get("onset") is not None:
                true_rows.append(dict(lead=t["onset"] - t["created"], queue=first - t["created"],
                                      travel=done - first, wait=done - t["onset"],
                                      n_assign=len(t["assigned"]), unanswered="done" not in t))
    return true_rows, false_dur, kinds_tot


def col(rows, key, fn=mean):
    return fn([r[key] for r in rows]) if rows else float("nan")


def main():
    seeds = [int(a) for a in sys.argv[1:]] or [1, 2, 3, 4, 5, 6]
    print("seeds", seeds)
    for trig in ("rule", "fuzzy"):
        rows, fdur, kinds = summarise(trig, seeds)
        print(f"\n== {trig} ==")
        print(f"true tasks {len(rows)}  unanswered {sum(r['unanswered'] for r in rows)}")
        print(f"lead (onset-created) mean {col(rows,'lead'):.2f}")
        print(f"queue (created->first assign) mean {col(rows,'queue'):.2f}  median {col(rows,'queue',median):.2f}  max {col(rows,'queue',max):.2f}")
        print(f"travel (first assign->done) mean {col(rows,'travel'):.2f}  median {col(rows,'travel',median):.2f}  max {col(rows,'travel',max):.2f}")
        print(f"true wait mean {col(rows,'wait'):.2f}  median {col(rows,'wait',median):.2f}  max {col(rows,'wait',max):.2f}")
        print(f"assignments per true task {col(rows,'n_assign'):.2f}")
        print(f"false tasks {len(fdur)}  mean duration {mean(fdur) if fdur else 0:.1f}s  total {sum(fdur):.0f}s over {len(seeds)} runs")
        print("event counts", kinds)


main()
