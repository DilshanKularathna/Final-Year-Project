"""Choose on development seeds and validate unchanged parameters on seeds 31-50."""

import argparse
import csv
import json
from collections import defaultdict
from pathlib import Path
from statistics import mean

HERE = Path(__file__).resolve().parent
PARAMS = ("w1", "w2", "w3", "k", "lambda", "theta_r", "trigger", "space", "crossing")


def _number(row, key, default=0.0):
    try:
        return float(row.get(key) or default)
    except ValueError:
        return default


def select(config_path, csv_path):
    config = json.loads(Path(config_path).read_text(encoding="utf-8"))
    criterion = config.get("criterion", {})
    tolerance = float(criterion.get("deliveries_within_pct", 0.05))
    metric = criterion.get("metric", "wait_mean_s")
    with Path(csv_path).open(newline="", encoding="utf-8") as f:
        rows = list(csv.DictReader(f))
    dev = [r for r in rows if 1 <= int(r["seed"]) <= 30]
    validation = [r for r in rows if 31 <= int(r["seed"]) <= 50]
    baselines = {}
    for r in dev:
        if r["method"] == "nearest":
            key = (int(r["seed"]), r["scenario"], r["budget"], *(r.get(p, "") for p in PARAMS))
            baselines[key] = r
    groups = defaultdict(list)
    for r in dev:
        if r["method"] == "nearest" or not r.get("wait_mean_s"):
            continue
        key = (r["method"], r["scenario"], r["budget"], *(r.get(p, "") for p in PARAMS))
        groups[key].append(r)
    choices = []
    for key, group in groups.items():
        baseline_delivery, candidate_delivery = [], []
        for r in group:
            bkey = (int(r["seed"]), r["scenario"], r["budget"], *(r.get(p, "") for p in PARAMS))
            base = baselines.get(bkey)
            if base is not None:
                baseline_delivery.append(_number(base, "deliveries"))
                candidate_delivery.append(_number(r, "deliveries"))
        if not baseline_delivery:
            continue
        base_mean, cand_mean = mean(baseline_delivery), mean(candidate_delivery)
        if cand_mean < base_mean * (1.0 - tolerance):
            continue
        choices.append((mean(_number(r, metric) for r in group), key, group,
                        base_mean, cand_mean))
    if not choices:
        raise ValueError("No candidate satisfies the delivery constraint on seeds 1-30")
    best = min(choices, key=lambda x: x[0]) if criterion.get("minimize", True) else max(choices, key=lambda x: x[0])
    _, key, _, base_mean, cand_mean = best
    method, scenario, budget, *values = key
    params = dict(zip(PARAMS, values))
    for name in ("w1", "w2", "w3", "lambda", "theta_r"):
        params[name] = float(params[name])
    params["k"] = int(params["k"]) if params["k"] else None

    val_group = [r for r in validation if r["method"] == method and r["scenario"] == scenario
                 and r["budget"] == budget and all(str(r.get(p, "")) == str(v if v is not None else "")
                 for p, v in zip(PARAMS, values)) and r.get("wait_mean_s")]
    val_baselines = {(int(r["seed"]), r["scenario"], r["budget"], *(r.get(p, "") for p in PARAMS)): r
                     for r in validation if r["method"] == "nearest"}
    paired_val = []
    for r in val_group:
        key = (int(r["seed"]), r["scenario"], r["budget"], *(r.get(p, "") for p in PARAMS))
        if key in val_baselines:
            paired_val.append((r, val_baselines[key]))
    if not val_group or not paired_val:
        raise ValueError("Chosen parameters lack candidate or nearest validation rows for seeds 31-50")
    chosen = {
        "method": method, "scenario": scenario, "budget": budget, "params": params,
        "criterion": criterion,
        "development": {"seeds": "1-30", metric: mean(_number(r, metric) for r in best[2]),
                        "candidate_deliveries": cand_mean, "nearest_deliveries": base_mean},
        "validation": {"seeds": "31-50", metric: mean(_number(r, metric) for r in val_group),
                       "candidate_deliveries": mean(_number(c, "deliveries") for c, _ in paired_val),
                       "nearest_deliveries": mean(_number(b, "deliveries") for _, b in paired_val),
                       "delivery_constraint_pass": mean(_number(c, "deliveries") for c, _ in paired_val)
                       >= mean(_number(b, "deliveries") for _, b in paired_val) * (1.0-tolerance)},
    }
    out = HERE / "results" / "chosen_params.json"
    out.parent.mkdir(exist_ok=True)
    out.write_text(json.dumps(chosen, indent=2), encoding="utf-8")
    print(f"Chosen setting saved to {out}")


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--config", required=True)
    p.add_argument("--csv", default="results/sweep.csv")
    a = p.parse_args()
    select(a.config, a.csv)


if __name__ == "__main__":
    main()
