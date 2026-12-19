---
name: warehouse-sim-builder
description: Build & verify MuJoCo warehouse simulation with A* planner, task scheduler, and allocator comparison. Enforces REP-103/105 frames, Stage 0 metrics, and regressions gates.
---

# Warehouse Simulation Builder Skill

## Scope
This skill covers the `smorphi_sim/` Python + MuJoCo simulation: 3 robots, 1 human worker, delivery + help tasks, two allocators (auction/nearest).

## Required Conventions

### Frames (REP-103 / REP-105)
- **World frame**: `map` (MuJoCo world, origin at warehouse center)
- **Robot base frames**: `r1_single`, `r2_single`, `r3_single` (body frames, z-up)
- **Human frame**: `human_worker` (body frame, z-up)
- All poses logged as (x, y, yaw) in metres/radians, world-frame unless noted
- Transform chain: `map` → robot/human body (no intermediate links)

### Coordinate Conventions
- MuJoCo uses Z-up, right-handed; 2D navigation uses (x, y) ground plane
- Aisle runs along y ≈ -1.5 (south of shelves)
- Human walks along y = -3.0 (south corridor)
- Work spots staggered at y = -1.9 / -1.1

### Safety Clearances
- Human safety radius: 0.8 m (planner `human_safety_radius`)
- Robot radius: √2 × 0.085 ≈ 0.12 m
- Planner inflation: `human_safety_radius + robot_radius` = 0.92 m
- Help approach pose: 1.0 m x-offset from human (`human_position.x - 1.0`)

## Stage 0 Gates (must pass before Stage 1)
Run `py -3.13 check_stage0.py` — all 20 runs (seeds 1–10 × auction/nearest) must satisfy:
1. **No time < 0.5 m** robot–human center distance
2. **No stuck robot** (holds same task ≥ 10 s, displacement ≤ 0.2 m)
3. **≥ 2 robots busy** at > 50 % of help requests
4. **Another robot within 1.2 m** in > 50 % of request intervals
5. **allocator_results.csv match** (deliveries & mean wait)

## Simulator Commands
```powershell
# Scripted check (must match reference_metrics.json)
py -3.13 main.py --duration 60 --seed 7 --allocator auction

# Random runs (180 s)
py -3.13 main.py --duration 180 --seed N --allocator auction --scenario random
py -3.13 main.py --duration 180 --seed N --allocator nearest --scenario random
```

## Forbidden Changes
- Do NOT edit `metrics.csv`, `reference_metrics.json`, XML models, old logs
- Do NOT change scenario settings, thresholds, or checks to make tests pass
- Do NOT add activity space, readiness, budget, or new allocators
- Allocator code must NOT import MuJoCo

## Key Files
- `main.py` — simulation loop, control, recovery logic
- `planner.py` — grid A* with static/dynamic occupancy
- `scheduler.py` — auction & nearest allocators (MuJoCo-independent)
- `random_scenario.py` — seeded scenario generation (work spots, deliveries, help)
- `check_stage0.py` — automated Stage 0 verification (writes `STAGE0_REPORT.md`)

## Logging
- Run logs: `run_logs/run_<scenario>_<allocator>_seed<seed>_<timestamp>.jsonl`
- Control steps at 0.1 s period (`CONTROL_PERIOD`)
- Events: `task_created`, `task_assigned`, `task_completed`, `planner_event`, `recovery_event`

## Robot Stuck Definition
A robot is "stuck" if it holds the **same task_id** for ≥ 10 s while its position never moves > 0.2 m from where it was at the start of that 10 s window.