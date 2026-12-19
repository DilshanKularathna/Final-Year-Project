# Architecture: Human-Aware Multi-Robot Warehouse System

## 1. Project Overview

**Goal:** Human-aware multi-robot perception and coordination for adaptive warehouse operations using Smorphy robots.

**Subsystems:**

| Layer | Path | Technology | Status |
|-------|------|------------|--------|
| Simulation | `smorphi_sim/` | Python + MuJoCo | Active, 3 robots + 1 human |
| Embedded | `multi_robot_platformio/` | PlatformIO + Arduino (ESP32) | Template, 4 robot envs |
| Research | `hamap/` | Python research framework | Core + sim + experiments |

---

## 2. Simulation Layer — `smorphi_sim/`

**Python + MuJoCo demonstration.** Three single-unit Smorphi robots coordinate warehouse deliveries around 1 human worker who sometimes asks for help. MuJoCo 4.1.0 physics, 0.002 s timestep, 8 m × 8 m walled warehouse with 3 static racks.

### Key files

| File | Role |
|------|------|
| `main.py` (692 lines) | Simulation setup, scripted + random scenarios, 0.1 s control loop, logging, CLI |
| `planner.py` (157 lines) | Grid A* navigation (0.1 m resolution), rack inflation, human/robot clearance zones |
| `scheduler.py` (240 lines) | Task allocation: `auction` (cost-based bidding) or `nearest` (distance-based). Task lifecycle: pickup → delivery, HUMAN_HELP preemption |
| `perception.py` (83 lines) | Noisy human tracking (σ=0.02), rangefinder reads (front/left/right per robot), intent labels (IDLE/SHELF_PICKING/WALKING/REQUESTING_HELP) |
| `random_scenario.py` (153 lines) | Seeded random scenario: robot starts, worker waypoints, work spots, delivery arrivals, help request times |
| `validate_warehouse.py` | Backward-compatible entry point to `main.py` |
| `social.py` / `test_social.py` | Social navigation module and tests |
| `verify_stuck.py` | Stuck robot verification |
| `check_stage0.py` / `STAGE0_REPORT.md` | Stage 0 verification and generated report |
| `warehouse_smorphi.xml` | Active 3-robot warehouse MuJoCo scene |
| `smorphi.xml` | Standalone single-robot scene (not loaded by main.py) |
| `metrics.csv` | Appended per-run summary |
| `allocator_results.csv` | Allocator comparison results |
| `reference_metrics.json` | Scripted check target: 3 deliveries, 1 help, 7.848 s mean/max wait, 0.900 m min distance |

### Control loop (0.1 s period)
1. Perception observe (noisy human state + rangefinders)
2. Human movement (scripted waypoints or random scenario)
3. Help request creation
4. Scheduler dispatch (auction or nearest)
5. Robot yield / no-path recovery
6. Robot motion (A* path following, aisle speed reduction)
7. Metrics logging

### Key parameters
| Parameter | Value |
|-----------|-------|
| Control period | 0.1 s |
| Robot cruise speed | 0.65 m/s |
| Robot aisle speed | 0.30 m/s |
| Human speed | 0.45 m/s |
| Human safety radius | 0.8 m |
| Robot radius | ~0.12 m |
| Planner clearance | 0.92 m |
| Grid resolution | 0.1 m |
| Grid bounds | −3.7 to 3.7 m |
| Replan interval | 0.4 s |

### Stage 0 targets (must pass before Stage 1)
1. No time < 0.5 m robot–human distance
2. No stuck robot (same task ≥ 10 s, displacement ≤ 0.2 m)
3. ≥ 2 robots busy at > 50 % of help requests
4. Another robot within 1.2 m in > 50 % of request intervals

**Current state:** Stage 0 partial. Staggered work spots fixed seed-4 nearest (8 → 40 deliveries), but seed-7 nearest still has a stuck robot (r3_single on `random_delivery_23`, ~33 s, max displacement 0.078 m).

---

## 3. Embedded Layer — `multi_robot_platformio/`

**PlatformIO project for 4 ESP32 robots.** Arduino framework, espressif32 platform, 115200 baud monitor.

### `platformio.ini` structure
- `[env]` — shared: Arduino framework, ArduinoJson ^7.0.0, shared lib dir
- `[env:robot1]` — ESP32, COM5
- `[env:robot2]` — ESP32-S3, COM6
- `[env:robot3]` — ESP32, COM7
- `[env:robot4]` — ESP32, COM8
- `[env:robot5]` / `[env:robot6]` — placeholders (commented out)

### Source structure
```
src/
  robot1/  robot2/  robot3/  robot4/  robot5/  robot6/
lib/       # shared modules (ArduinoJson, Smorphi libraries)
```

### Planned firmware architecture (not yet implemented)
- FreeRTOS tasks: `motor_control` (5 ms), `encoder_read` (2 ms), `imu_read` (10 ms), `microros_agent` (event), `watchdog` (50 ms)
- **200 ms hardware motor watchdog** (mandatory): stops motors if `/cmd_vel` not received
- Hardware: Motor PWM (GPIO 18/19), Encoder A/B (34/35, 36/39), I2C IMU (21/22), UART micro-ROS (1/3)
- micro-ROS transport: UART 921600 baud or WiFi UDP
- ROS 2 topics: `/cmd_vel` (sub), `/odom`, `/imu/data`, `/joint_states`, `/esp32/heartbeat` (pub)

---

## 4. Research Layer — `hamap/`

**Human-Aware Metric Occupancy & Planning.** Python research framework with no ROS imports in core.

### Structure
```
hamap/
  core/
    grid.py          # metric grid and coordinate transforms
    slots.py         # time-of-day slots and bin boundaries
    counters.py      # O/D indicators, duplicate-safe accumulation, lazy decay
    fusion.py        # detection records, confidence gating, global association
    risk.py          # Pbar, P, f, g, Rraw, spatial max spread, UCB hook
    planner.py       # 8-connected weighted A*, octile heuristic, edge cost
    keepout.py       # human keep-out mask, replan predicate
    interfaces.py    # PoseProvider, DetectionSource, MapClient, Controller protocols
  sim/
    world.py         # three warehouse layouts, obstacle maps
    humans.py        # schedule-driven motion, behavior scenarios
    schedule.py      # shifts, breaks, zone probabilities
    robot.py         # holonomic kinematics, path following
    sensor.py        # FOV/range/occlusion/detection/noise model
    network.py       # delivery latency, packet loss, clock offsets
    engine.py        # deterministic fixed-step headless simulation
  adapters/
    ros2_stub.md     # future ROS 2 adapter contract (no ROS imports yet)
  experiments/
    configs/         # YAML experiment configurations
    baselines.py
    runner.py
    metrics.py
    analysis.py
    replay.py
  viz/
    pygame_viewer.py # optional live viewer and log replay
```

### Planned phases (docs/PLAN.md)
- **Phase 1** — pure core (grid, slots, counters, fusion, risk, planner, keepout + unit tests)
- **Phase 2** — simulator and experiments (world, engine, baselines, runner, metrics, analysis)
- **Phase 3** — report (environment setup, run listing, metrics, figures, limitations)

---

## 5. Cross-Cutting Conventions

### Frame conventions (REP-103/105)
| Frame | Parent | Description |
|-------|--------|-------------|
| `map` | — | World origin (warehouse center, z-up) |
| `odom` | `map` | Fused odometry |
| `base_link` | `odom` | Robot chassis center |
| `camera_link` | `base_link` | Camera optical frame (z-forward) |
| `lidar_link` | `base_link` | 2D LiDAR frame (z-up) |
| `human_worker` | `map` | Human pose |

### ROS 2 QoS profiles
| Topic | Profile |
|-------|---------|
| `/tf`, `/tf_static` | TRANSIENT_LOCAL + RELIABLE |
| `/scan` (LiDAR) | SENSOR_DATA (BEST_EFFORT, VOLATILE) |
| `/camera/image_raw` | SENSOR_DATA |
| `/human/pose` | RELIABLE, VOLATILE, depth=10 |
| `/cmd_vel` | RELIABLE, VOLATILE, depth=10 |

### Safety clearances
| Clearance | Value | Context |
|-----------|-------|---------|
| Human safety radius | 0.8 m | Planner `human_safety_radius` |
| Robot radius | ~0.12 m | √2 × 0.085 |
| Planner clearance | 0.92 m | human + robot |
| Emergency stop | 0.5 m | robot–human center distance |
| Help approach | 1.0 m lateral offset | from worker position |

---

## 6. Known Limitations

- **No deadlock recovery** — A* no-path causes robot stop; recovery logic incomplete
- **Scripted human route** — fixed waypoints, no autonomous replanning
- **No physical payload** — pickup/delivery = reaching coordinates only
- **No wheel kinematics** — planar X/Y velocity actuators abstract movement
- **No encoder feedback** — simulation only; ESP32 firmware not yet integrated
- **Sampled distance metric** — sampled at 0.1 s intervals, not continuous
- **Rule-based intent** — not learned from cameras/gestures

---

## 7. Kilo Code Configuration

**`.kilo/kilo.jsonc`:**
- `model`: `kilo/nvidia/nemotron-3.5-super-vl:free`
- `small_model`: `google/gemini-3.8-flash`
- `reasoning_display`: `headline`
- Agents: plan (gemini-4-hydrogen), code (nemotron), debug (nemotron)
- MCPs: context7, sequential-thinking

**`.kilo/agent/`:** code (primary), sim-specialist, firmware-specialist, robotics-review (read-only subagent)

**`.kilo/skills/`:** warehouse-sim-builder, pi-ros2-perception, esp32-hw-debug

**`.kilo/command/`:** warehouse-feature (autonomous pipeline), research-doc (read-only docs)

---

## 8. Directory Tree (key files)

```
Final-Year-Project/
├── .kilo/
│   ├── kilo.jsonc
│   ├── agent/
│   │   ├── code.md
│   │   ├── sim-specialist.md
│   │   ├── firmware-specialist.md
│   │   └── robotics-review.md
│   ├── command/
│   │   ├── warehouse-feature.md
│   │   └── research-doc.md
│   └── skills/
│       ├── warehouse-sim-builder/
│       ├── pi-ros2-perception/
│       └── esp32-hw-debug/
├── smorphi_sim/
│   ├── main.py, planner.py, scheduler.py, perception.py
│   ├── random_scenario.py, social.py, test_social.py
│   ├── check_stage0.py, verify_stuck.py, validate_warehouse.py
│   ├── warehouse_smorphi.xml, smorphi.xml
│   ├── metrics.csv, allocator_results.csv, reference_metrics.json
│   ├── STAGE0_REPORT.md, SIMULATION_OVERVIEW.md
│   ├── backups/, run_logs/, docs/
│   └── docs/CODEX_PLAN.md
├── multi_robot_platformio/
│   ├── platformio.ini, COMMANDS.md, README.md
│   ├── src/robot1/...robot6/
│   └── lib/
├── hamap/
│   ├── core/ (grid, slots, counters, fusion, risk, planner, keepout, interfaces)
│   ├── sim/ (world, humans, robot, sensor, network, schedule, engine)
│   ├── adapters/ros2_stub.md
│   ├── experiments/ (configs, baselines, runner, metrics, analysis, replay)
│   └── viz/pygame_viewer.py
├── docs/
│   ├── PLAN.md, human_aware_risk_map.tex, sim_to_real_checklist.md
│   ├── SCAN_REPORT.md, MOD_README.md, MOD_ASSUMPTIONS.md, MOD_DISCOVERY.md
│   └── RESULTS_README.md
├── Robot/test_1/
├── Sim/config.py
├── PROGRESS.md, PROGRESS_ARCHIVE.md
├── README.md
└── architecture.md
```
