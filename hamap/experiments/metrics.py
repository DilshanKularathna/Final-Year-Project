"""Deterministic metric serialization and profile sidecar."""

import csv
import json
from pathlib import Path


METRIC_FIELDS = [
    "minimum_human_distance_m", "near_miss_count", "collision_count",
    "path_length_m", "path_length_overhead_vs_shortest", "risk_exposure",
    "throughput_tasks", "throughput_tasks_per_hour",
    "map_error", "map_staleness_mean_s", "human_occupied_observed_fraction",
]


def write_metrics(path: str | Path, rows: list[dict]) -> None:
    """Write stable CSV bytes (fixed columns and numeric formatting)."""
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    fields = ["seed", "layout", "planner", "configuration", *METRIC_FIELDS]
    with path.open("w", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, fieldnames=fields, lineterminator="\n")
        writer.writeheader()
        for row in rows:
            out = {key: row[key] for key in ("seed", "layout", "planner", "configuration")}
            out.update({key: format(float(row[key]), ".12g") for key in METRIC_FIELDS})
            writer.writerow(out)


def write_profile(path: str | Path, profiles: list[dict]) -> None:
    """Record wall-clock planning measurements separately from deterministic metrics."""
    Path(path).write_text(json.dumps(profiles, sort_keys=True, indent=2) + "\n", encoding="utf-8")

