"""Replay newline-delimited robot pose/detection logs into the pure risk core."""

import argparse
import json
from collections import defaultdict
from pathlib import Path

import numpy as np

from hamap.core.counters import CounterStore
from hamap.core.fusion import Detection, fuse_detections
from hamap.core.risk import RiskConfig, risk_layers
from hamap.core.slots import SlotConfig, bin_index, time_slot


def replay_records(lines: list[dict], risk_config: RiskConfig = RiskConfig()) -> dict[str, np.ndarray]:
    """Purely replay already-parsed records and return map layers/counters."""
    if not lines or lines[0].get("type") != "header":
        raise ValueError("first log line must be a header with grid dimensions and cell_size_m")
    header = lines[0]
    rows, cols = int(header["rows"]), int(header["cols"])
    slot_cfg = SlotConfig(int(header.get("slots", 24)),
                          float(header.get("seconds_per_day", 86400)),
                          float(header.get("bin_seconds", 1)))
    counters = CounterStore((rows, cols), slot_cfg.slots_per_day,
                            float(header.get("counter_half_life_s", 14 * 86400)))
    seen = np.zeros((rows, cols), bool)
    last = np.full((rows, cols), np.nan)
    grouped: dict[int, dict] = defaultdict(lambda: {
        "observed": np.zeros((rows, cols), bool), "detections": []})
    sensor_records = []
    for record in lines[1:]:
        sensor_records.extend(record.get("sensor_reports", [record]))
    for record in sensor_records:
        if "capture_time_s" not in record:
            continue
        timestamp = float(record["capture_time_s"]) - float(record.get("clock_offset_s", 0.0))
        b = bin_index(timestamp, slot_cfg)
        current = grouped[b]
        for row, col in record.get("observed_cells", []):
            current["observed"][int(row), int(col)] = True
        for item in record.get("detections", []):
            current["detections"].append(Detection(
                float(item["x_map_m"]), float(item["y_map_m"]), timestamp,
                float(item["confidence"]), int(record["robot_id"]),
                float(item.get("heading_rad", 0)), float(item.get("speed_m_s", 0)),
                item.get("local_track_id")))
    cell = float(header.get("cell_size_m", 0.5))
    for b in sorted(grouped):
        payload = grouped[b]
        fused = fuse_detections(payload["detections"],
                                confidence_min=float(header.get("confidence_min", 0.5)),
                                tau_g=float(header.get("tau_g", 0.3)),
                                d0=float(header.get("d0", 0.5)),
                                sigma_loc=float(header.get("sigma_loc", 0.0)),
                                k_sigma=float(header.get("k_sigma", 1.0)))
        detected = np.zeros((rows, cols), bool)
        for detection in fused:
            col_idx = int(np.floor(detection.x / cell))
            row_idx = int(np.floor(detection.y / cell))
            if 0 <= row_idx < rows and 0 <= col_idx < cols:
                detected[row_idx, col_idx] = True
                seen[row_idx, col_idx] = True
                if not np.isfinite(last[row_idx, col_idx]) or detection.timestamp > last[row_idx, col_idx]:
                    last[row_idx, col_idx] = detection.timestamp
        timestamp = (b + 1) * slot_cfg.bin_seconds
        counters.add_reports(b, timestamp, time_slot(timestamp, slot_cfg),
                             payload["observed"], detected)
        counters.finalize_bin(b)
    end_time = max((float(line["capture_time_s"]) - float(line.get("clock_offset_s", 0.0))
                    for line in sensor_records if "capture_time_s" in line), default=0.0)
    det, obs = counters.effective(end_time)
    layers = risk_layers(det, obs, time_slot(end_time, slot_cfg), end_time, seen, last,
                         risk_config, cell)
    return {**layers, "ndet": counters.ndet, "nobs": counters.nobs,
            "has_seen": seen, "last_seen": last}


def replay(input_path: str | Path, output_path: str | Path,
           risk_config: RiskConfig = RiskConfig()) -> None:
    lines = [json.loads(line) for line in Path(input_path).read_text(encoding="utf-8").splitlines() if line]
    result = replay_records(lines, risk_config)
    output_path = Path(output_path)
    output_path.parent.mkdir(parents=True, exist_ok=True)
    np.savez_compressed(output_path, **result)


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("input_log")
    parser.add_argument("output_npz")
    args = parser.parse_args()
    replay(args.input_log, args.output_npz)

