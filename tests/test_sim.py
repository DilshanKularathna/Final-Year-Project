import json
import subprocess
import sys

import numpy as np

from hamap.sim.engine import SimConfig, Simulation
from hamap.sim.sensor import Sensor, SensorConfig
from hamap.sim.world import Warehouse
from hamap.experiments.replay import replay_records


def test_core_import_does_not_load_pygame_or_simulator():
    code = "import sys; import hamap.core; assert 'pygame' not in sys.modules; assert 'hamap.sim' not in sys.modules"
    subprocess.run([sys.executable, "-c", code], check=True)


def test_simulation_same_seed_produces_identical_state_and_metrics():
    config = SimConfig(duration_s=2.0, dt=0.1, robots=1, humans=1, seed=221,
                       layout="open", task_period_s=2)
    first_metrics, first_log = Simulation(config).run()
    second_metrics, second_log = Simulation(config).run()
    first_metrics.pop("planning_time_mean_s")
    second_metrics.pop("planning_time_mean_s")
    assert first_metrics == second_metrics
    assert json.dumps(first_log, sort_keys=True) == json.dumps(second_log, sort_keys=True)


def test_sensor_footprint_is_bounded_by_range_and_static_occlusion():
    world = Warehouse.from_layout("dense")
    sensor = Sensor(world, SensorConfig(range_m=6, fov_deg=360))
    x, y = world.grid.cell_center(3, 2)
    visible = sensor.footprint(x, y, 0)
    assert visible.shape == world.free.shape
    assert np.all(visible <= world.free)
    # The dense layout shelf occupies this target cell; it cannot be observed.
    assert not visible[1, 4]
    # This free cell is inside range, but a shelf blocks its ray from the sensor.
    assert world.free[1, 9]
    assert not visible[1, 9]


def test_offline_pose_detection_log_replay():
    records = [
        {"type": "header", "rows": 4, "cols": 4, "cell_size_m": 0.5},
        {"robot_id": 1, "capture_time_s": 1.0, "observed_cells": [[1, 1]],
         "detections": [{"x_map_m": 0.75, "y_map_m": 0.75,
                         "confidence": 0.9, "local_track_id": 1}]},
    ]
    result = replay_records(records)
    assert result["ndet"][1, 1, 0] == 1
    assert result["nobs"][1, 1, 0] == 1



def test_pretrain_history_is_independent_of_live_ground_truth():
    sim = Simulation(SimConfig(duration_s=1.0, robots=1, humans=1, seed=3, pretrain_days=1))
    assert not np.shares_memory(sim.counters.nobs, sim._truth_obs)
    assert sim._truth_obs.sum() == 0
    before = sim.counters.nobs.sum()
    sim.step(0.0)
    # Ground truth accumulates every free cell; the map must not see that.
    assert sim._truth_obs.sum() == sim.world.free.sum()
    assert sim.counters.nobs.sum() - before < sim.world.free.sum()


def test_clock_offset_reaches_server_detection_timestamps():
    def fused_times(offset_ms):
        cfg = SimConfig(duration_s=3.0, robots=1, humans=3, seed=5, layout="open",
                        clock_offsets_ms=(offset_ms,),
                        sensor=SensorConfig(range_m=20, fov_deg=360))
        sim = Simulation(cfg)
        sim.run()
        return np.nanmax(sim.last_seen) if np.isfinite(sim.last_seen).any() else None
    base, shifted = fused_times(0), fused_times(200)
    assert base is not None and shifted is not None
    assert abs((shifted - base) - 0.2) < 1e-6


def test_cell_size_changes_resolution_not_warehouse_size():
    coarse = Warehouse.from_layout("aisles", 0.5)
    fine = Warehouse.from_layout("aisles", 0.25)
    assert fine.grid.rows == 2 * coarse.grid.rows and fine.grid.cols == 2 * coarse.grid.cols
    for w in (coarse, fine):
        assert w.grid.rows * w.grid.cell_size == coarse.grid.rows * 0.5
    assert fine.packing and fine.dock and fine.charging
    assert all(fine.free[c] for c in fine.packing + fine.dock + fine.charging)


def test_static_baseline_uses_obstacle_inflation_cost():
    sim = Simulation(SimConfig(duration_s=1.0, planner="static", layout="aisles"))
    cost = sim._static_cost_map
    assert cost.shape == sim.world.free.shape
    assert np.all((cost >= 0) & (cost <= 1))
    assert cost[sim.world.free].max() > 0 and cost[sim.world.free].min() == 0


def test_viewer_replays_saved_log_headless(tmp_path, monkeypatch):
    import pytest
    pytest.importorskip("pygame")
    monkeypatch.setenv("SDL_VIDEODRIVER", "dummy")
    from hamap.viz.pygame_viewer import replay

    sim = Simulation(SimConfig(duration_s=1.0, robots=1, humans=1, seed=2, cell_size=0.25))
    _, log = sim.run()
    path = tmp_path / "run.jsonl"
    header = {"type": "header", "rows": sim.world.grid.rows, "cols": sim.world.grid.cols,
              "cell_size_m": 0.25, "free": sim.world.free.astype(int).tolist()}
    path.write_text("\n".join(json.dumps(r) for r in [header, *log]) + "\n", encoding="utf-8")
    shot = tmp_path / "last.png"
    shown = replay(path, cell_size_px=8, fps=1000, max_frames=len(log), screenshot=str(shot), loop=False)
    assert shown == len(log)
    assert shot.exists() and shot.stat().st_size > 0


def test_keepout_reaches_robot_well_within_tau_vis():
    """Fast layer must deliver keep-out before tau_vis expires (spec: f_fast >= v_h/Delta)."""
    cfg = SimConfig(duration_s=6.0, robots=1, humans=3, seed=5, layout="open",
                    sensor=SensorConfig(range_m=20, fov_deg=360), planner="proposed_full")
    sim = Simulation(cfg)
    first_detection = first_local_keepout = None
    for i in range(int(cfg.duration_s / cfg.dt)):
        now = i * cfg.dt
        sim.step(now)
        if first_detection is None and sim.detected_memory:
            first_detection = now
        if first_local_keepout is None and sim.local_keepout[0].any():
            first_local_keepout = now
    assert first_detection is not None and first_local_keepout is not None
    assert first_local_keepout - first_detection <= 0.3


def test_streamed_log_matches_in_memory_log_and_keeps_nothing_in_ram():
    import io
    config = SimConfig(duration_s=2.0, robots=1, humans=1, seed=8, layout="open")
    _, memory_log = Simulation(config).run()
    stream = io.StringIO()
    sim = Simulation(config)
    _, returned = sim.run(log_stream=stream)
    assert returned == [] and sim._log == []
    streamed = [json.loads(line) for line in stream.getvalue().splitlines()]
    assert json.dumps(streamed, sort_keys=True) == json.dumps(memory_log, sort_keys=True)


def test_log_every_s_thins_frames_without_changing_metrics():
    config = SimConfig(duration_s=5.0, robots=1, humans=1, seed=8, layout="open")
    full_metrics, full = Simulation(config).run()
    thin_metrics, thin = Simulation(config).run(log_every_s=1.0)
    assert [round(f["t"], 6) for f in thin] == [0.0, 1.0, 2.0, 3.0, 4.0]
    for m in (full_metrics, thin_metrics):
        m.pop("planning_time_mean_s")
    assert full_metrics == thin_metrics
    _, none = Simulation(config).run(keep_log=False)
    assert none == []


def test_runner_logging_policy_writes_only_selected_seed_logs(tmp_path):
    import pytest
    yaml = pytest.importorskip("yaml")
    from hamap.experiments.runner import run_config
    cfg = {"simulation": {"duration_s": 2.0, "dt": 0.1, "robots": 1, "humans": 1, "layout": "open"},
           "planners": ["shortest"], "seeds": [1, 2], "layouts": ["open"],
           "logging": {"seeds": "first", "every_s": 1.0}, "output_dir": str(tmp_path / "out")}
    path = tmp_path / "cfg.yaml"
    path.write_text(yaml.safe_dump(cfg), encoding="utf-8")
    metrics_path, _ = run_config(path)
    logs = sorted((tmp_path / "out").glob("run_*.jsonl"))
    assert len(logs) == 1 and "seed1_" in logs[0].name
    lines = logs[0].read_text(encoding="utf-8").splitlines()
    assert json.loads(lines[0])["type"] == "header" and len(lines) == 1 + 2
    assert len(metrics_path.read_text(encoding="utf-8").splitlines()) == 1 + 2
