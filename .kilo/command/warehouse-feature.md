---
description: End-to-end warehouse robotics feature builder with verification gates
agent: code
model: kilo-auto/free
---

# /warehouse-feature — End-to-End Feature Builder

Execute the user's requested feature using the autonomous multi-agent pipeline with strict verification gates.

## Phase 1: Explore (read-only)
Spawn `@explore` to map existing code:
```
> task tool: explore -- "Map all MuJoCo XML models, Python simulation modules, PlatformIO ESP32 source files, and HAMAP research modules in the workspace. Return paths, line counts, and brief descriptions."
```

## Phase 2: Parallel Implementation
Spawn `@sim-specialist` and `@firmware-specialist` in parallel via `task` tool:

**@sim-specialist** (model: `google/gemini-4-hydrogen`) — `smorphi_sim/`:
- MuJoCo warehouse scene (`warehouse_smorphi.xml`, `smorphi.xml`)
- Python simulation: `main.py`, `planner.py` (grid A*), `scheduler.py` (auction/nearest), `perception.py` (noisy human tracking)
- Random scenario generation: `random_scenario.py`
- Stage 0 metrics gates: `check_stage0.py`, `STAGE0_REPORT.md`
- REP-103/105 frame conventions

**@firmware-specialist** (model: `kilo-auto/free`) — `multi_robot_platformio/`:
- PlatformIO ESP32 project (`platformio.ini`, `src/robot1/`–`robot6/`)
- 200 ms hardware motor watchdog (mandatory)
- Encoder odometry + IMU fusion
- micro-ROS transport (UART/Wi-Fi)

## Phase 3: Pi / HAMAP Integration (direct in code mode)
- micro-ROS agent ↔ ROS 2 bridge nodes
- Human pose estimator (camera/LiDAR fusion)
- Safety watchdog: stop if `/human/pose` lost > 500 ms
- Local costmap with 0.92 m human clearance
- `hamap/` research integration (no ROS imports in core)

## Phase 4: Automated Test/Build Gate (MANDATORY)
Before concluding, all must pass:
```
pio run                          # 0 errors, 0 warnings
py -3.13 main.py --duration 60 --seed 7 --allocator auction   # matches reference_metrics.json exactly
pytest                           # all unit tests pass
```

## Phase 5: Audit Gate (MANDATORY)
Run `@robotics-review` (model: `kilo-auto/free`, read-only) on all modified files:
```
> task tool: robotics-review -- "Audit all changes for: human-proximity fail-safes, ROS 2 QoS compatibility, ESP32 watchdog timers, sim-to-real parity, REP-103/105 compliance, cross-domain contract alignment, edge-case race conditions, safety-stop latency. Report findings with severity and fixes."
```
Fix any CRITICAL/MAJOR issues before finishing.

## Usage
```
/warehouse-feature "Add dynamic human trajectory replanning with ESP32 emergency stop"
```
