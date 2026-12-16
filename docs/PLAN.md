# Phase 0 implementation plan

This plan follows the authoritative specification in `docs/human_aware_risk_map.tex`. It uses the pasted task's model summary for orientation while keeping optional research variants outside v1. No source-code changes are authorized by this phase; the next action is to wait for approval.

## Proposed module layout

```text
hamap/
  core/
    grid.py          # metric grid and coordinate transforms
    slots.py         # time-of-day slots and bin boundaries
    counters.py      # O/D indicators, duplicate-safe bin accumulation, lazy decay
    fusion.py        # detection records, confidence gate, global association, keep-out inputs
    risk.py          # Pbar, P, f, g, Rraw, spatial max spread and UCB hook
    planner.py       # 8-connected weighted A*, octile heuristic, edge cost
    keepout.py       # recent-human keep-out mask and replan predicate
    interfaces.py   # PoseProvider, DetectionSource, MapClient, Controller protocols
  sim/
    world.py        # three metric warehouse layouts and obstacle map
    humans.py       # schedule-driven motion and behavior-change scenarios
    schedule.py     # shifts, breaks, zone probabilities, truck events
    robot.py        # holonomic kinematics, path following, collision avoidance
    sensor.py       # FOV/range/occlusion/detection/noise/confidence model
    network.py      # delivery latency, packet loss, clock offsets, fast/slow map layers
    tasks.py        # task arrivals and nearest-free-robot assignment
    engine.py       # deterministic fixed-step headless simulation and history generation
  viz/
    pygame_viewer.py # optional live viewer and log replay
  experiments/
    configs/        # YAML smoke, baselines, matrix and sensitivity configs
    baselines.py
    runner.py
    metrics.py
    analysis.py
  adapters/
    ros2_stub.md    # future adapter contract; no ROS imports
tests/
  test_core_*.py
  test_sim_*.py
docs/
  SCAN_REPORT.md
  PLAN.md
  human_aware_risk_map.tex
  RESULTS_README.md (Phase 3)
  sim_to_real_checklist.md
legacy/
  ...              # existing Pygame application after migration approval
```

Adjustments from the proposed layout: `slots.py` owns slot math; `counters.py` owns bin semantics and lazy decay; the central risk and fusion modules stay separate for direct unit testing. The existing Pygame code will be copied/moved only after approval, preserving it as a runnable legacy app. No code in `legacy/` should be imported by `hamap/core`.

## Work sequence after approval

### Phase 1 — pure core

1. Establish `hamap` package and immutable/dataclass configurations with validation. Define typed domain records and interfaces. Ensure core import closure is standard library plus NumPy only.
2. Implement metric grid and time-slot/bin utilities.
3. Implement per-bin `O`/`D` accumulation, duplicate protection, `D <= O`, counter invariants, lazy half-life decay, and timestamp max behavior.
4. Implement fusion with map-frame detections, confidence filtering, cross-robot temporal/spatial gating, and global nearest-neighbor assignment. Define deterministic tie behavior.
5. Implement hierarchical smoothed probabilities, `f`, recency `g`, raw risk, spatial maximum spread, and the uncertainty/UCB method signature. Document the correlated standing-person sample-size limitation and add the risk-driven observation-value hook.
6. Implement 8-connected weighted A* with octile heuristic, hard keep-out cells, and replanning predicate. Compare with a Dijkstra reference on small grids.
7. Add focused unit/property tests for equations, extreme values, duplicate/out-of-order reports, decay equivalence, bounds, planner optimality, and seeded determinism. Do not implement v2 yet.

### Phase 2 — simulator and experiments

1. Move the old Pygame app into `legacy/` as a coherent runnable snapshot; do not edit it in place or silently reuse its model. Carry attribution comments for any copied source. Preserve its old entry point/instructions.
2. Build the headless world and engine behind the core interfaces. Add three layouts, scheduled human behavior, holonomic robot kinematics, tasks, local avoidance, and configurable sensor/network/clock models.
3. Add coarse history generation and per-cell/slot ground-truth occupancy. Add deterministic episode initialization and log/replay format.
4. Add planner baselines and ablations with the same world, seeds, and task stream. Keep the model equation and baseline differences explicit in config.
5. Add YAML-driven experiment runner, metrics, multiprocessing, uncertainty intervals, CSV/Parquet output, and analysis figures. Include all executed configurations in the report.
6. Add optional Pygame viewer and saved-run replay. Confirm core imports when Pygame is unavailable through an isolated import check.
7. Add ROS-free adapter documentation and real-robot calibration/logging/ground-truth checklist.

The task asks for small commits during Phases 2 and full tests after each step. This workspace has no evident Git history/commit convention established by the scan, and the working tree is already dirty. Do not commit or stage existing user changes. Before making any commits, inspect repository branch/status and use commits only if the user confirms they want repository history changed; code work itself can be delivered as reviewable file changes.

### Phase 3 — report

1. Record exact environment/setup and one-command reproduction instructions for each experiment/configuration.
2. List all runs and configurations, observed metrics, generated figures, and limitations without implying unrun results.
3. End `RESULTS_README.md` with assumptions, limitations, and open questions. Do not write results until the experiment runner has actually produced them.

## Questions for approval / later decisions

1. **Approve Phase 1 and Phase 2 code work using this layout and the TeX baseline equation?** Until approval, this turn stops after this plan.
2. The paper's optional normalized occupancy `P/(P+P_ref)` is described as a possible adjustment if `f` is weak. The plan excludes it from required v1 and records it as a separately versioned ablation only if requested after baseline results. Confirm if you want it included in the experiment matrix.
3. The paper parameter table expresses `m0,m` in bins and labels 600 bins as 10 minutes for `tau=1 s`. Keep them as bin counts, with durations derived from `tau`.
4. The scan found uncommitted/untracked work across `Sim/`, `MCDA/`, snapshots, and the TeX spec. The plan preserves those changes. Confirm whether Phase 2 should create commits, or leave all work uncommitted for your review.
5. Existing hardware, teleoperation, and vSLAM code remains outside this simulator build; only the requested ROS adapter stub and checklist are planned.
