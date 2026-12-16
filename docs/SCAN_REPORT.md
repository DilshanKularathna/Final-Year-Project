# Phase 0 scan report

Scan date: 2026-11-19  
Scope: current repository, with a detailed trace of `Sim/`, its MCDA dependency, and `experiments/run_mod_demo.py`. No existing project file was edited during the scan.

## 1. Inventory

### Existing simulation and direct dependencies

| File | Purpose; main classes/functions; entry point |
|---|---|
| `Sim/main.py` | Interactive application entry point (`main`, `_draw_proxemic_zones`, `_draw_hud`). Creates the world, agents, coordinator, optional MoD objects, then runs the Pygame event/update/render loop. |
| `Sim/config.py` | Shared module-level constants for display, grid, robot/human motion, proxemics, robot states, MCDA weights, and MoD feature parameters. No config object or CLI parser. |
| `Sim/environment.py` | `Warehouse` owns the 18x32 grid, shelves, pickup/dropoff zones, coordinate transforms, random walkable selection, neighbor lookup, A*, ARA*, space-time WHCA* search, and Pygame drawing. |
| `Sim/human.py` | `HumanWorker` selects random walkable destinations, follows a grid route, pauses at destinations, exposes position/velocity/intent, and draws the human. |
| `Sim/robot.py` | `SmorphiRobot` has task/state transitions, waypoint motion, simplified localization belief, position helpers, and drawing. Despite the class name, its simulated body follows waypoint vectors; there is no mecanum wheel model. |
| `Sim/coordinator.py` | `Coordinator` assigns random pick-and-deliver tasks, applies human/robot safety yielding, evaluates MCDA actions, samples route risk, and creates/restores risk-based detours. Adds `MCDA/` to `sys.path` at import time. |
| `Sim/decision_graph.py` | Pygame `_sdl2` window (`DecisionGraphWindow`) for visualizing MCDA candidate evaluations. |
| `Sim/mod/__init__.py` | Convenience exports for MoD engine, map, sensor, overlay, and risk hook. Importing this package also imports the Pygame overlay. |
| `Sim/mod/static_map.py` | `StaticMap` converts warehouse grid coordinates to metric/cell coordinates, exposes obstacle mask, and saves/loads NPZ. |
| `Sim/mod/mod_core.py` | `MoDConfig` and `MapOfDynamics`: prototype observation-window counters, Beta-style smoothing, recency, risk, serialization, and coverage queries. NumPy vectorization is used for array layers. |
| `Sim/mod/visibility.py` | `VisibilityEstimator` produces visible-cell masks by ray casting against the static obstacle grid. |
| `Sim/mod/detection.py` | `HumanDetection` data record and `HumanDetector`; supports ground-truth and a simplified dynamic/LiDAR-like mode, visibility/line-of-sight checks, and cell stamping. |
| `Sim/mod/planner_hook.py` | `risk_at` and `edge_cost` helpers. They are not the paper's full 8-connected risk-weighted A* planner. |
| `Sim/mod/overlay.py` | `MoDOverlay` renders risk/probability/recency/coverage views, controls, sensor FOV and detections, and exports snapshots. |
| `Sim/tests/test_mod.py` | Existing pytest coverage of prototype MoD bounds/configuration, recency, visibility, learning, multi-robot OR aggregation, persistence, and feature-flag behavior. |
| `Sim/tests/test_mcda_control.py` | Existing coordinator/MCDA unit tests using dummy warehouse/robot objects. |
| `Sim/README.md` | Current architecture narrative, run instructions, controls, MCDA notes, and focused test commands. Some counts/values in its overview do not match current `config.py`. |
| `MCDA/models.py` | Dataclasses for `EnvironmentContext`, `CandidateAction`, `CriteriaWeights`, and `ActionEvaluation`. |
| `MCDA/agents/base.py` | Abstract `BaseEvaluatorAgent` contract. |
| `MCDA/agents/safety.py` | Safety criterion evaluator. |
| `MCDA/agents/traffic.py` | Traffic criterion evaluator. |
| `MCDA/agents/urgency.py` | Deadline/urgency criterion evaluator. |
| `MCDA/agents/__init__.py` | Exports evaluator classes. |
| `MCDA/arbiter.py` | `MCDMArbiterNode` normalizes evaluator results and combines scores. |
| `MCDA/graph.py` | `WarehouseDecisionGraph` registers evaluators, evaluates candidate actions, and logs/returns the winner. |
| `MCDA/main.py` | Standalone MCDA demonstration entry point (`main`). |
| `MCDA/test_simple.py` | Script-style MCDA checks; pytest-compatible test functions also exist. |
| `experiments/run_mod_demo.py` | Pygame demonstration runner (`run_demo`, `generate_plot`, `ScriptedAisleHuman`, `__main__`). Seeds global Python and NumPy RNGs, simulates scripted aisles, writes CSV/PNG/NPZ, and checks a hand-crafted ordering. The module docstring calls the run headless, but it initializes a display and draws snapshots. |
| `experiments/mod_demo_log.csv` | Previously generated sample MoD demonstration CSV; not a runner or general experiment result set. |

### Other repository files and artifacts

These files are present but are not imported by the Pygame simulation above. They should remain outside its migration unless the user later expands scope.

| Paths | Purpose |
|---|---|
| `README.md`, `LICENSE`, `.gitignore` | Repository overview, license, and ignore rules. |
| `docs/human_aware_risk_map.tex` | Authoritative model and validation specification for this work. See the comparison below. |
| `docs/MOD_README.md`, `docs/MOD_DISCOVERY.md`, `docs/MOD_ASSUMPTIONS.md` | Existing prototype design/assumption notes. |
| `Teleoperation/smorphi_mqtt_control_two_robots.py`, `Teleoperation/script_test.py` | MQTT teleoperation scripts; import `paho-mqtt`. |
| `Robot/test_1/smorphi_mqtt_control/smorphi_mqtt_control.ino` | Arduino/ESP32 robot control sketch. |
| `vSLAM Test ESP32 CAM/host_pipeline.py`, `vSLAM Test ESP32 CAM/vslam_landmark_test.py` | Host-side camera/landmark prototypes; import OpenCV and NumPy (the larger script also uses socket/threading). |
| `vSLAM Test ESP32 CAM/esp32cam_streamer/esp32cam_streamer.ino`, `vSLAM Test ESP32 CAM/smorphi_controller/smorphi_controller.ino` | ESP32 camera streaming and controller sketches. |
| `multi_robot_platformio/platformio.ini`, `multi_robot_platformio/README.md`, `multi_robot_platformio/COMMANDS.md`, `.gitignore` | PlatformIO setup and commands for embedded fleet firmware. |
| `multi_robot_platformio/src/robot1/main.cpp` … `robot6/main.cpp` | Firmware entry points/configurations for six robot targets. |
| `multi_robot_platformio/lib/RobotComms/RobotComms.h`, `.cpp` | Embedded robot communications library. |
| `multi_robot_platformio/lib/MotorDriver/MotorDriver.h`, `.cpp` | Embedded motor driver library. |
| `outputs/mod_demo_metrics.csv`, `outputs/static_map.npz` | Generated demo metrics and saved static map. |
| `outputs/mod_snapshots/*.png`, `Sim/outputs/mod_snapshots/*.png` | Generated demonstration snapshots/plots. These are artifacts, not source modules. |
| `.claude/settings.local.json`, `.kilo/.gitignore`, `.kilo/agents/data.md`, `multi_robot_platformio/.claude/settings.local.json` | Local tooling/agent configuration and notes. |
| `multi_robot_platformio/.pio/**` | PlatformIO build products and downloaded dependencies; generated files, not part of the simulation source inventory. |

There is no Python dependency manifest at the repository root or under `Sim/`. Direct simulation imports require Python, Pygame, and NumPy; plotting in the demo uses Matplotlib; tests use pytest. The MCDA source itself is standard-library Python. Hardware-side dependencies are separate (including PlatformIO/Arduino libraries and MQTT/OpenCV packages for their respective prototypes).

## 2. Current behavior, with code references

Line references below are to the current working-tree files.

| Concern | Current implementation |
|---|---|
| World and grid | `Sim/config.py:12-21` sets 1280x720 pixels and 40-pixel cells (32x18). `Sim/environment.py:32-62` constructs an in-memory grid; `:124-172` builds walkable waypoints and neighbors. Coordinate units are pixels in the simulator, then converted by `StaticMap` (`Sim/mod/static_map.py:20-110`). |
| Shelves and zones | `Sim/environment.py:63-123` places repeated shelf blocks and pickup/dropoff cells. Layout is fixed in code, not loaded from text/image, and there is one layout. |
| Human agents | `Sim/human.py:26-88` initializes `HumanWorker` and selects random A* destinations; `:89-130` moves toward waypoints and pauses for randomized frame counts. Humans do not collide with each other and do not follow shift/zone schedules. |
| Robots and motion | `Sim/robot.py:19-108` initializes the robot/task state and localization placeholder; `:109-169` advances task states and follows waypoints by a fixed pixels-per-frame step. It has no acceleration limit or explicit mecanum body-velocity model. |
| Sensing, FOV, range, occlusion | `Sim/main.py:115-150` conditionally wires sensing; `:202-235` calls visibility and detection per robot every rendered frame. `Sim/mod/visibility.py:16-95` computes a ray-based visible mask using configured FOV/range; `:96+` contains the Bresenham ray helper. `Sim/mod/detection.py:39-109` defines detector modes and configurable probability/noise; `:110-247` implements ground-truth/dynamic checks and line of sight. These models are prototypes, not a capture-time pose pipeline or calibrated sensor. |
| Existing risk/cost map | `Sim/mod/mod_core.py:25-90` configures a different model; `:93-181` OR-accumulates visible/human masks across robots in a time window; `:206-257` increments counters and recomputes risk; `:258-307` exposes/persists layers. It uses one all-day probability, a Beta prior, optional exponential forgetting, and `alpha*prob + beta*recency`; it does not implement time slots, hierarchical priors, explicit `H`, exact lazy counter decay, spatial max spread, or keep-out. `Sim/mod/planner_hook.py:12-42` supplies lookup/cost helpers. |
| Path planning | `Sim/environment.py:173-235` is 4-connected A* with Manhattan heuristic; `:236-314` is ARA*; `:315-377` provides bounded space-time search for reservations. Task assignment uses ARA* in `Sim/coordinator.py:311-324`. Risk is sampled for candidate-route scoring (`:134-155`), and detour generation marks cells at risk >= 0.25 as blocked (`:157-185`); there is no 8-connected A* minimizing the paper's weighted edge equation. |
| Tasks and order handling | `Sim/coordinator.py:311-324` randomly selects pickup/dropoff points for idle robots and plans both legs. `Sim/robot.py:71-101,109-169` handles task states and dwell periods. There are no arrival schedules, queueing model, or order workload configuration. |
| Metrics and logging | Coordinator logs transitions/actions to stdout (`Sim/coordinator.py:325-330`). `experiments/run_mod_demo.py:215-220,247-303` writes a fixed set of sampled aisle means and ever-observed coverage to CSV; `:374-430` plots the series. No per-run experiment schema, ground-truth map error, collision/near-miss or throughput aggregation, planning-time measurement, or confidence intervals. Existing CSV/PNG/NPZ files are examples from prior runs. |
| Time stepping and randomness | `Sim/main.py:183-185,247-265` sets `dt=1/FPS`, updates frame-based agents, then increments simulation time; `clock.tick(FPS)` throttles the loop. Many updates use fixed pixels/frame or integer frame pauses. Global `random` is used in `main.py:103-112`, `environment.py:157-160`, `human.py:67-86,117`, `coordinator.py:311-324`, and the demo. The demo seeds global Python/NumPy RNGs (`experiments/run_mod_demo.py:147-155`) but the interactive main has no seed option. |

## 3. Coupling, headless operation, determinism, speed

- Simulation state, Pygame imports, input, drawing, and timing are coupled. `environment.py`, `human.py`, `robot.py`, and `decision_graph.py` import Pygame at module scope; `main.py` owns the loop and input. `MoDOverlay` also imports Pygame.
- There is no supported headless engine/CLI. `run_mod_demo.py` opens a display, calls Pygame drawing/saving, and writes files despite its docstring's “headless” wording. The pure numerical part of `mod_core.py` can be instantiated separately, but it still depends on the simulator's `StaticMap` and configuration path.
- Determinism is not guaranteed for the interactive simulation: global RNG has no explicit seed, and rendering-clock frame pacing affects how much simulated time is advanced per wall second. The demo seeds both global RNGs, but detector random draws and code paths must still be held identical to reproduce a run. There is no byte-stable output guarantee.
- The interactive loop targets 60 frames/s and sleeps through `clock.tick(FPS)`. No headless steps/second benchmark is available because no headless runner exists; actual throughput was not benchmarked in this read-only scan. Visibility ray casting is recomputed per robot per frame when MoD is enabled, while route planning/detour scans can add work.

## 4. Keep / refactor / replace / discard

| Component | Recommendation | Reason |
|---|---|---|
| Warehouse geometry and shelf idea | Keep concept; refactor into simulator-independent world/grid data | Fixed pixel/Pygame world is useful as one seed layout, but target needs metric grids and at least three layouts. |
| `Warehouse.draw`, HUD, overlays, decision graph UI | Keep as viewer ideas; replace/move rendering behind `hamap/viz` | Rendering and events prevent headless use and contaminate model imports. |
| `HumanWorker` random waypoint motion | Keep small pieces only; replace behavior model | It can exercise motion, but it is random, frame-based, unscheduled, and has no human-human collision avoidance. |
| `SmorphiRobot` task state machine and waypoint following | Refactor | Task/state concepts are reusable; motion needs metric units, `dt`, holonomic kinematics, limits, localization noise, and local obstacle avoidance. |
| A*, ARA*, WHCA* code | Refactor/reference; replace paper planner | Current graph is 4-connected and distance-based. Target requires 8-connected risk-weighted A* plus keep-out/replanning tests. |
| MCDA evaluators and arbiter | Keep as optional decision-policy research code; decouple | They may be useful for separate action-selection experiments but are not required to calculate the paper's risk-map path cost. |
| `MapOfDynamics` counters/risk | Keep as historical prototype/reference; replace model implementation | Existing one-slot/windowed formula and config differ materially from the authoritative v1 equations. Do not silently reinterpret old outputs as v1 results. |
| Visibility/detection prototype | Refactor | Existing ray visibility and detector scaffolding can inform a grid ray-casting model, but sensor capture time, multi-robot association, latency, packet loss, and deterministic RNG injection are missing. |
| Demo CSV, plots, snapshots, saved map | Keep as historical artifacts with provenance | They are outputs from an earlier prototype, not target experiment results. |
| Embedded, teleoperation, and vSLAM sources | Keep out of Phase 1/2 migration | Separate prototypes and runtime dependencies; the requested real-robot work is documentation/stubs only. |

## 5. Bugs and risks observed

1. **Frame-dependent physics.** Human/robot speed and dwell times are mostly pixels/frame and frames. A slow frame changes physical speed in real seconds; the main loop advances a fixed `dt` after each rendered frame rather than using elapsed wall time (`Sim/main.py:183-185,247-265`; `Sim/human.py:89-130`; `Sim/robot.py:109-169`).
2. **Global and mixed random sources.** `random` and `np.random` are module-global; constructing/spawning entities and detecting humans can consume different streams. A single seed is not injected into components.
3. **Duplicate behavior is only partially equivalent to spec.** Prototype MoD ORs robot masks within one observation window, which does guard duplicate cell reports in a window, but it has no detection-record fusion/association and updates `last_seen` by assignment (`Sim/mod/mod_core.py:148-180`), not `max()` for out-of-order timestamps.
4. **Potential stale duplicate last-seen.** A delayed older report can overwrite a newer `last_seen` in `integrate`; negative elapsed time is later forced to a small positive `eps` during risk calculation, not handled with timestamp max semantics (`Sim/mod/mod_core.py:164-171,236-247`).
5. **Risk configuration does not satisfy target invariants.** Current `MoDConfig` defaults to `alpha=0.6`, `beta=0.3` and validates `alpha+beta < 1` (`Sim/mod/mod_core.py:25-70`), while the paper requires positive weights summing to one. Its `risk=alpha*prob+beta*recency` does not match the stated `f+g` semantics because prototype `recency` is unscaled before beta and probability uses a different prior.
6. **Observation-window alignment.** Windows begin at the first integration call and close when elapsed time reaches `window_s`; calls after a long time gap close only one window and attribute the accumulated mask to the close time (`Sim/mod/mod_core.py:182-204`). This is not the specification's absolute per-bin indicator stream and lazy per-slot update.
7. **Sensor footprint semantics differ.** Visibility is discrete ray coverage and detection stamping uses human-radius cells, but the target separates footprint observation indicators and fused point detections. Existing time-in-window OR handles simultaneous robots but cannot model message delay/clock offsets.
8. **Visualization imports block optional/headless usage.** `Sim/mod/__init__.py` eagerly imports `overlay.py`, which imports Pygame. Importing an apparently numerical `mod` package therefore requires Pygame.
9. **Planner mismatch.** Current routes are four-connected and do not optimize the target edge cost; the heuristic/property in the paper has not been tested against Dijkstra. Risk thresholding can disconnect a route without the paper's explicit keep-out semantics.
10. **Fixed layout/units.** Grid is hard-coded at 32x18 with 40-pixel cells and one shelf arrangement. `PIXELS_PER_METER` is a fixed conversion, so reported metric behavior depends on this calibration.
11. **Potential route and loop cost.** `_make_detour` scans every warehouse cell and samples risk (`Sim/coordinator.py:157-185`); repeated MCDA evaluations are inside the frame loop. No planning-time telemetry is recorded.
12. **Documentation/config drift.** `Sim/README.md` describes four robots/two humans and some parameter values; current `Sim/config.py:26-41` sets five robots and three humans. The README's claim about a headless demo conflicts with its Pygame implementation.
13. **Existing working-tree changes.** At scan start, `git status --short` showed local modifications across `MCDA/`, `Sim/`, tests, snapshots, an untracked `Sim/decision_graph.py`, and an untracked `docs/human_aware_risk_map.tex`. Those edits are preserved; no files were moved or overwritten.

## 6. Gaps against target Sections 3–7

| Target area | Current gap |
|---|---|
| Section 3, v1 model | No hourly slot dimension, lazy per-slot decay, hierarchical prior, `H`/max timestamp recency, spatial max spread, paper-specific A*, keep-out, or replanning trigger implementation. Existing MoD is a distinct prototype. |
| Section 3, v2 | No moving-human direction histogram, opposition cost, or directed edge cost. Keep deferred until v1 acceptance. |
| Section 4, pure core | No `hamap/core`; core boundaries/interfaces absent. Existing numerical code imports simulator map/config and package exports transitively import Pygame. No injected `numpy.random.Generator`, required dataclasses/type contract, full invariant/property tests, or Dijkstra comparison. |
| Section 5, simulator | No headless deterministic engine, map files/three layouts, acceleration-limited holonomic robots, human schedules/shifts/behavior change, task arrivals/throughput, calibrated configurable sensor with confidence/false positives/latency, network/clock simulation, or history pretraining and ground-truth occupancy table. Existing demo has scripted aisle walkers, one layout, and visible-only operation. |
| Section 5, viewer | Existing Pygame drawing can inform a viewer, but it is coupled to live state and has no general log replay interface for robots, paths, keep-out, and map layers. |
| Section 6, experiments | No baseline matrix, YAML configs, repeated seeds/parallel runner, full ground-truth metrics, CIs, or analysis pipeline. The demo's aisle ordering assertion is a designed scenario check, not paper validation. |
| Section 7, robot readiness | No ROS adapter contract/stub, log replay tool, clock procedure, sensor calibration checklist, or ground-truth acquisition procedure. Existing embedded/teleoperation code is not connected to the model. |

## 7. Paper spec comparison and scan disposition

`docs/human_aware_risk_map.tex` is present and treated as authoritative. I compared its v1 equations and parameter table with the pasted summary: the core equations and starting values agree, including `alpha+beta=1`, `T_slow=30 s`, the 600-bin prior strength, and the risk-weighted edge cost. The TeX also discusses an optional normalized-occupancy variant as a possible future adjustment if `f` proves too weak; the pasted summary defines the baseline `f=alpha*P`. The implementation plan keeps the baseline equation and treats any normalization as out of v1 unless explicitly authorized after validation. No blocking spec conflict was found in the baseline required for this scan.

The TeX parameter table calls `m0,m=600` “600 bins (10 min)”; this duration assumes the default 1 s bin. The target implementation should express these as bin counts and document the implied duration when `tau` changes.
