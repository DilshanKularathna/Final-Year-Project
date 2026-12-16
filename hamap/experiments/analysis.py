"""Summarize experiment CSV files and save simple figures."""

import argparse
import csv
import json
import math
from pathlib import Path

import numpy as np


def analyze(metrics_csv: str | Path, output_dir: str | Path) -> list[dict]:
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    with Path(metrics_csv).open(encoding="utf-8", newline="") as stream:
        rows = list(csv.DictReader(stream))
    output = Path(output_dir)
    output.mkdir(parents=True, exist_ok=True)
    grouped = {}
    for row in rows:
        key = (row["layout"], row["planner"], row["configuration"])
        grouped.setdefault(key, []).append(row)
    summaries = []
    for (layout, planner, configuration), group in sorted(grouped.items()):
        for metric in ("risk_exposure", "near_miss_count", "throughput_tasks_per_hour", "map_error"):
            values = np.asarray([float(row[metric]) for row in group], dtype=float)
            values = values[np.isfinite(values)]
            if not len(values):
                mean, low, high = math.nan, math.nan, math.nan
            else:
                mean = float(np.mean(values))
                margin = 0.0 if len(values) < 2 else 1.96 * float(np.std(values, ddof=1)) / math.sqrt(len(values))
                low, high = mean - margin, mean + margin
            summaries.append({"layout": layout, "planner": planner,
                              "configuration": configuration, "metric": metric,
                              "n": len(values), "mean": mean,
                              "ci95_low": low, "ci95_high": high})
    summary_path = output / "analysis_summary.csv"
    if summaries:
        with summary_path.open("w", newline="", encoding="utf-8") as stream:
            writer = csv.DictWriter(stream, fieldnames=list(summaries[0]), lineterminator="\n")
            writer.writeheader()
            writer.writerows(summaries)
    for metric in ("risk_exposure", "near_miss_count", "throughput_tasks_per_hour", "map_error"):
        selected = [item for item in summaries if item["metric"] == metric]
        names = [f"{item['layout']}:{item['planner']}" for item in selected]
        means = [item["mean"] for item in selected]
        errors = [(item["ci95_high"] - item["ci95_low"]) / 2 for item in selected]
        fig, ax = plt.subplots(figsize=(9, 4))
        ax.errorbar(range(len(names)), means, yerr=errors, fmt="o", capsize=3)
        ax.set_xticks(range(len(names)), names)
        ax.set_ylabel(metric.replace("_", " "))
        ax.tick_params(axis="x", labelrotation=25)
        ax.grid(axis="y", alpha=0.25)
        fig.tight_layout()
        fig.savefig(output / f"{metric}.png", dpi=150)
        fig.savefig(output / f"{metric}.pdf")
        plt.close(fig)
    return summaries


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("metrics_csv")
    parser.add_argument("output_dir")
    args = parser.parse_args()
    analyze(args.metrics_csv, args.output_dir)

