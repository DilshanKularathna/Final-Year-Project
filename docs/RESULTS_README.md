# Validation simulator reproduction guide

## Current status

The headless v1 core, simulator scaffold, baseline switches, smoke runner, log replay, and optional viewer are implemented. The smoke configuration ran successfully across all eight baseline labels and completed in under two minutes on the current development machine. It is an integration check, not research evidence. The 20-seed validation/network/sensitivity matrices have **not** been run, and no comparative conclusion is reported here.

The map model follows the required baseline `f=alpha*P`, `g=beta*exp(-lambda*dt)`, `Rraw=f+g`, Gaussian max spread, and risk-weighted 8-connected A*. The optional normalized occupancy in the paper is not enabled. v2 direction histograms are not implemented.

## Environment

Requires Python 3.10+, NumPy, PyYAML, and pytest. Pygame is only needed for the optional viewer; Matplotlib is only needed for analysis figures. The core package imports without Pygame or ROS.

The tested environment is `environment.yml` (conda-forge, Python 3.12, includes PyBullet, which has no Windows wheels on PyPI):

```powershell
conda env create -f environment.yml
conda activate hamap
python -m pytest tests -q
```

Viewer: `python -m hamap.viz.pygame_viewer results/smoke/<run>.jsonl` replays a log; `python -m hamap.viz.pygame_viewer --live configs/smoke.yaml` runs a simulation live.

From the repository root:

```powershell
python -m hamap.experiments.runner configs/smoke.yaml
```

This writes `results/smoke/metrics.csv`, JSONL run logs, a `run_manifest.json` listing the logs from the latest invocation, and `results/smoke/planning_profile.json`. The smoke file runs a short 20-second episode with all eight planner variants. It should complete in under two minutes on an ordinary development machine.

## Experiments

The configs are runnable through the same entry point:

```powershell
python -m hamap.experiments.runner configs/baselines.yaml
python -m hamap.experiments.runner configs/network.yaml
python -m hamap.experiments.runner configs/sensitivity.yaml
python -m hamap.experiments.runner configs/behavior_change.yaml
```

`baselines.yaml` runs shortest path, static costmap, visible-human cost, single-slot map, `f` only, `g` only, full time-slot `f+g`, and full model without spatial spread over three layouts and 20 seeds. `network.yaml` varies fleet size, relative clock offsets, latency, and packet loss. `sensitivity.yaml` sweeps sensor geometry, alpha, recency/counter half-life, spread width, planner weight, and cell size. `behavior_change.yaml` shifts the simulated busy interval from morning to afternoon after day three and compares single-slot and full time-slot maps.

Each config writes deterministic metric rows to its `results/<suite>/metrics.csv`, planning wall-clock measurements to `planning_profile.json`, and replayable per-run JSONL logs. The runner accepts a `workers` setting and uses multiprocessing when it is greater than one. The baseline/network/sensitivity configs use 20 seeds. Their full matrices can take substantial compute time; the full suites have not been launched as part of this implementation pass.

To create tables and PDF/PNG figures from a completed suite:

```powershell
python -m hamap.experiments.analysis results/baselines/metrics.csv results/baselines/figures
```

The analysis writes mean and approximate 95% confidence interval summaries to `analysis_summary.csv`, grouped by layout, planner, and the non-seed configuration. Configurations with fewer than two valid runs have a zero-width interval; do not interpret that as evidence of certainty.

## Reproducibility and timing

The deterministic CSV excludes measured planning wall time, because wall-clock duration varies between runs even when the simulated trajectory is identical. Planning timings are recorded in the separate profile sidecar. The same seed/configuration is expected to reproduce the metric CSV and simulated trajectory log byte-for-byte in the same Python/NumPy environment; the wall-time profile is not byte-stable.

## Replay

Replay one simulator run in the optional Pygame viewer:

```powershell
python -m hamap.viz.pygame_viewer results/smoke/run_aisles_proposed_full_seed17_<config-id>.jsonl
```

Use Space to pause, Right Arrow to step, and Escape to exit. The viewer displays risk, current keep-out cells, humans, robots, and planned paths. Cell-size display defaults to 0.5 m; pass `--cell-size-m` for another map resolution.

Real robot pose/detection records use the newline-delimited JSON format in `sim_to_real_checklist.md` and can be replayed into a core map archive:

```powershell
python -m hamap.experiments.replay robot_log.jsonl replayed_map.npz
```

The raw hardware replay requires `observed_cells` per bin; detections alone cannot reconstruct which cells the sensor observed without rerunning a calibrated sensor model.

## Verification performed

- `python -m pytest tests/test_core.py tests/test_sim.py Sim/tests/test_mod.py MCDA/test_simple.py -q -p no:cacheprovider` — 34 passed after the final core/simulator/replay changes.
- `python -m hamap.experiments.runner configs/smoke.yaml` — completed successfully in about six seconds; the deterministic metrics CSV SHA-256 matched across two consecutive executions after the final simulator changes.
- The repository-wide `pytest` collection cannot run cleanly as currently laid out: it imports `Teleoperation/script_test.py`, which prompts on stdin and connects to an MQTT broker at import time, and it encounters access-denied `pytest-cache-files-*` directories. In the explicitly selected project suite, one existing dirty-tree test, `Sim/tests/test_mcda_control.py::test_mcda_detour_action_replaces_path_and_sets_reroute_speed`, fails because current `Sim/config.py` sets a detour speed ratio of 0.85 while the test expects 0.5. Neither the teleoperation script nor the MCDA config/test was changed for this work.

## What is not yet established

- No 20-seed suite has been run, so there are no paper results, statistical comparisons, plots, or evidence that one planner improves safety/throughput.
- The current simulator is a validation scaffold: global schedule activity is simplified, detector false positives and probability are simplified, the truth table is coarse, and no calibrated Smorphi data is available.
- The experiment matrix code expands listed dimensions as a Cartesian product. The sensitivity suite is large; run targeted subsets first if compute resources are limited, and report every subset actually executed.
- The behavior-change suite is multi-day and may be expensive. It has not been optimized for large-scale runs.
- Map fusion uses deterministic min-cost matching across robot pairs and indicator masks for final duplicate protection. It is an emulation, not a production fleet server.
- Spatial risk spread and risk-weighted costs are implemented, but uncertainty-aware UCB calibration remains a deliberate TODO because standing-human bins are correlated.

## Assumptions, limitations, and open questions

- One grid cell is square; the current simulator grid axes are metric map coordinates.
- Shelf cells are opaque and static. People and robots are simplified point agents for map updates and use conservative local proximity stopping.
- The default prior strengths are 600 bins; their 10-minute interpretation assumes 1-second bins.
- The current “single-slot” baseline uses a one-day counter half-life and aggregates time slots; this is an engineering baseline approximating the paper's description.
- Task workload and zone visit probabilities are synthetic and should be calibrated against a warehouse schedule before drawing operational conclusions.
- The nearest-free-robot assigner, sensor model, and network parameters are placeholders pending measured workloads, sensor specifications, localization error, and network logs.
- Effective sample size for repeated observations of a standing person remains unresolved; no UCB output should be treated as calibrated until this is measured or modeled.
- The planned real-robot effort should first establish capture-time pose interpolation, sensor detection curves, clock offset bounds, and independent ground truth using overhead ArUco tracking or motion capture.
