"""Run configured deterministic headless warehouse experiments.

Example: ``python -m hamap.experiments.runner configs/smoke.yaml``
"""

import argparse
from concurrent.futures import ProcessPoolExecutor
import hashlib
from itertools import product
import json
from pathlib import Path

import yaml

from hamap.experiments.baselines import BASELINES, validate_baseline
from hamap.experiments.metrics import write_metrics, write_profile
from hamap.sim.engine import SimConfig, Simulation
from hamap.sim.sensor import SensorConfig
from hamap.sim.world import Warehouse
from hamap.core.risk import RiskConfig


def _log_header(cfg: SimConfig, every_s: float | None) -> dict:
    world = Warehouse.from_layout(cfg.layout, cfg.cell_size)
    grid_rows, grid_cols = world.grid.shape
    return {"type": "header", "rows": grid_rows, "cols": grid_cols,
            "free": world.free.astype(int).tolist(),
            "cell_size_m": cfg.cell_size, "slots": 24,
            "seconds_per_day": 86400, "bin_seconds": cfg.map_bin_s,
            "confidence_min": cfg.sensor.confidence_min,
            "log_every_s": every_s}


def _run_one(item: dict) -> tuple[dict, dict]:
    """Run one simulation in a worker; its replay log is streamed straight to disk."""
    sim = Simulation(SimConfig(**item["simulation"]))
    log_path, every_s = item["log_path"], item["log_every_s"]
    if log_path is None:
        metrics, _ = sim.run(keep_log=False)
    else:
        path = Path(log_path)
        path.parent.mkdir(parents=True, exist_ok=True)
        with path.open("w", encoding="utf-8", newline="\n") as stream:
            header = _log_header(sim.cfg, every_s)
            stream.write(json.dumps(header, sort_keys=True, separators=(",", ":")) + "\n")
            metrics, _ = sim.run(log_stream=stream, log_every_s=every_s)
    row = {**item["record"], **metrics}
    profile = {"seed": item["record"]["seed"], "layout": item["record"]["layout"],
               "planner": item["record"]["planner"],
               "planning_time_mean_s": metrics["planning_time_mean_s"]}
    return row, profile


def _should_log(seed: int, seeds: list, policy) -> bool:
    """``logging.seeds``: "all", "first", "none", or an explicit list of seeds."""
    if policy in (None, "all"):
        return True
    if policy == "none":
        return False
    if policy == "first":
        return seed == int(seeds[0])
    return seed in {int(s) for s in policy}


def run_config(path: str | Path) -> tuple[Path, Path]:
    source = Path(path)
    config = yaml.safe_load(source.read_text(encoding="utf-8")) or {}
    base = config.get("simulation", {})
    output = Path(config.get("output_dir", "results"))
    planners = [validate_baseline(p) for p in config.get("planners", ["proposed_full"])]
    seeds = config.get("seeds", [base.get("seed", 1)])
    matrix = config.get("matrix", {})
    dims = {
        "robots": matrix.get("robot_counts", [base.get("robots", 2)]),
        "latency_s": matrix.get("latencies_s", [base.get("latency_s", 0.0)]),
        "packet_loss": matrix.get("packet_loss", [base.get("packet_loss", 0.0)]),
        "clock_offsets_ms": matrix.get("clock_offsets_ms", [base.get("clock_offsets_ms", [0])]),
        "sensor.fov_deg": matrix.get("sensor_fovs_deg", [base.get("sensor", {}).get("fov_deg", 180.0)]),
        "sensor.range_m": matrix.get("sensor_ranges_m", [base.get("sensor", {}).get("range_m", 5.0)]),
        "risk.alpha": matrix.get("alphas", [base.get("risk", {}).get("alpha", 0.3)]),
        "risk.half_life_recency": matrix.get("recency_half_lives_s", [base.get("risk", {}).get("half_life_recency", 30.0)]),
        "counter_half_life_days": matrix.get("counter_half_lives_days", [base.get("counter_half_life_days", 14.0)]),
        "sigma_loc_m": matrix.get("localization_noise_m", [base.get("sigma_loc_m", 0.0)]),
        "risk.sigma": matrix.get("sigmas_m", [base.get("risk", {}).get("sigma", 0.75)]),
        "risk_weight": matrix.get("risk_weights", [base.get("risk_weight", 4.0)]),
        "cell_size": matrix.get("cell_sizes_m", [base.get("cell_size", 0.5)]),
    }
    if config.get("matrix_mode") == "one_at_a_time":
        baseline = tuple(values[0] for values in dims.values())
        combinations = [baseline]
        for index, values in enumerate(dims.values()):
            for value in values[1:]:
                case = list(baseline)
                case[index] = value
                combinations.append(tuple(case))
    else:
        combinations = list(product(*dims.values()))
    log_cfg = config.get("logging", {}) or {}
    log_policy = log_cfg.get("seeds", "all")
    log_every_s = log_cfg.get("every_s")
    if log_every_s is not None:
        log_every_s = float(log_every_s)
    task_items = []
    for layout in config.get("layouts", [base.get("layout", "aisles")]):
        for planner in planners:
            for seed in seeds:
                for values in combinations:
                    sim_data = dict(base)
                    sim_data["seed"], sim_data["layout"], sim_data["planner"] = int(seed), layout, planner
                    record = {"seed": int(seed), "layout": layout, "planner": planner}
                    for key, value in zip(dims, values):
                        if key.startswith("sensor."):
                            sensor = dict(sim_data.get("sensor", {}))
                            sensor[key.split(".", 1)[1]] = value
                            sim_data["sensor"] = sensor
                        elif key.startswith("risk."):
                            risk = dict(sim_data.get("risk", {}))
                            risk[key.split(".", 1)[1]] = value
                            if key.endswith("alpha"):
                                risk["beta"] = 1.0 - float(value)
                            sim_data["risk"] = risk
                        else:
                            sim_data[key] = value
                        record[key] = value
                    sim_data["sensor"] = SensorConfig(**sim_data.get("sensor", {}))
                    sim_data["risk"] = RiskConfig(**sim_data.get("risk", {}))
                    sim_data["clock_offsets_ms"] = tuple(sim_data.get("clock_offsets_ms", [0]))
                    parameter_record = {k: v for k, v in record.items() if k != "seed"}
                    canonical = json.dumps(parameter_record, sort_keys=True, separators=(",", ":"))
                    record["configuration"] = canonical
                    log_path = None
                    if _should_log(int(seed), seeds, log_policy):
                        suffix = hashlib.sha1(canonical.encode()).hexdigest()[:8]
                        log_path = str(output / f"run_{layout}_{planner}_seed{int(seed)}_{suffix}.jsonl")
                    task_items.append({"simulation": sim_data, "record": record,
                                       "log_path": log_path, "log_every_s": log_every_s})
    workers = max(1, int(config.get("workers", 1)))
    if workers == 1:
        results = [_run_one(item) for item in task_items]
    else:
        with ProcessPoolExecutor(max_workers=workers) as pool:
            results = list(pool.map(_run_one, task_items))
    rows = [row for row, _ in results]
    profiles = [profile for _, profile in results]
    metrics_path = output / "metrics.csv"
    profile_path = output / "planning_profile.json"
    write_metrics(metrics_path, rows)
    write_profile(profile_path, profiles)
    (output / "run_manifest.json").write_text(
        json.dumps({"runs": [
            {"seed": item["record"]["seed"],
             "configuration": item["record"]["configuration"],
             "log_file": (None if item["log_path"] is None
                          else str(Path(item["log_path"]).relative_to(output)))}
            for item in task_items]},
                   sort_keys=True, indent=2) + "\n", encoding="utf-8")
    return metrics_path, profile_path


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("config", help="YAML experiment config")
    args = parser.parse_args()
    metrics, profile = run_config(args.config)
    print(f"metrics: {metrics}")
    print(f"planning profile: {profile}")


if __name__ == "__main__":
    main()

