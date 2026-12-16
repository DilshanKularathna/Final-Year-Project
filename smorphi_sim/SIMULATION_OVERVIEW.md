# Smorphi Warehouse Simulation Overview

## Purpose and scope

This folder contains a Python and MuJoCo demonstration of three single-unit Smorphi robots coordinating warehouse deliveries while a human worker moves between a shelf and a packing/request area. It is intended to demonstrate task allocation, grid path planning, basic range sensing, human-intent labels, and summary metrics.

It is a simplified simulation. Robot and human travel are controlled by planar velocity actuators; the robots do not use simulated wheel rotation, motor electrical dynamics, or the Arduino `smorphi_single` library. The robots are fixed single units: this setup does not model four-module robots or O/I shape changes.

## MuJoCo model files

### `warehouse_smorphi.xml` - active warehouse model

`main.py` loads this file using a path relative to `main.py`, so it can be run from another working directory. It defines the complete scene used in the current warehouse simulation:

- **World:** MuJoCo model `smorphi_human_warehouse`, SI-scale coordinates, gravity `-9.81 m/s^2`, and a `0.002 s` physics timestep.
- **Warehouse:** An 8 m by 8 m walled area, a floor, three static storage racks, and a green packing/request zone centered at `(2.2, -2.2)`.
- **Robots:** `r1_single`, `r2_single`, and `r3_single`. Each is rendered as a roughly `0.17 m x 0.17 m` chassis with stacked decks and four wheel visuals. The chassis mass is `1.8 kg`. Each robot has X/Y slide joints and a yaw hinge, plus X/Y/yaw velocity actuators. The actuators abstract planar movement; the visible wheels are not independently driven.
- **Human:** `human_worker`, rendered from capsule and sphere geoms with a combined nominal geom mass of `20 kg`. It has X/Y slide joints and a yaw hinge. Its X/Y actuators use `kv="250"`. Leg visuals have collision disabled to prevent floor contact from locking the slide joints. The human's route is prescribed by `main.py` rather than chosen by an autonomous human controller.
- **Range sensors:** Each robot has front, left, and right MuJoCo `rangefinder` sensors, each with a `3 m` cutoff (nine sensors total).
- **Robot contact geometry:** The chassis participates in MuJoCo contact; the decks, wheel visuals, and sensor details are visual-only. Navigation also applies software-defined obstacle and clearance rules.

The Python planner's rack rectangles are an approximate 2D representation of the rack footprints in the XML. The planner uses bounds of approximately `-3.7 m` to `3.7 m`; it does not derive its occupancy grid automatically from MuJoCo geometry.

### `smorphi.xml` - standalone single-robot model

This is a separate, single-robot scene for viewing or simulating one Smorphi unit on a floor. It defines one `smorphi_single` body, the same general chassis/deck/wheel appearance, X/Y/yaw joints, and velocity actuators (`move_x`, `move_y`, `rotate_yaw`). It does not contain the warehouse, the human, the three-robot fleet, or the warehouse task system. The current `main.py` does **not** load this file; it loads `warehouse_smorphi.xml`.

### `validate_warehouse.py`

This is a compatibility launcher that imports and runs `main.main()`. It uses the same active warehouse model and command-line options as `main.py`.

## Python modules and responsibilities

### `main.py`

Initializes MuJoCo, perception, the planner, the scheduler, robots, and the worker route. It runs either headless or with MuJoCo's passive viewer, updates controls every `0.1 s` of simulation time, prints a status line about every `5 s`, and writes one metrics row when the run ends.

The default scenario defines three delivery jobs:

| Task | Pickup `(x, y)` m | Delivery `(x, y)` m |
|---|---:|---:|
| `delivery_A` | `(-2.45, 1.25)` | `(1.55, -2.95)` |
| `delivery_B` | `(-2.45, -1.05)` | `(2.85, -2.95)` |
| `delivery_C` | `(2.65, 2.8)` | `(2.35, -2.95)` |

These are logical task coordinates; the current model does not attach a physical payload to a robot or animate loading/unloading.

The worker starts at `(0.5, -1.5)`, walks to a shelf point near `(-0.05, -1.12)`, pauses for four simulation seconds, then walks to `(2.0, -2.0)` near the packing/request zone. Once a help task is completed, the worker walks to a clear station at `(2.8, -0.8)` and stays there. This is a scripted route, not a planner-generated human path.

### `perception.py`

Reads the nine rangefinder values from MuJoCo. It reads the worker's position and planar velocity from the model, then adds seeded Gaussian noise with standard deviation `0.02` to those values. The intent label is selected from thresholds and proximity to configured areas:

- `WALKING`: estimated speed above `0.12 m/s`.
- `SHELF_PICKING`: near one of the configured shelf points and estimated speed at or below `0.12 m/s`.
- `REQUESTING_HELP`: within `0.65 m` of `(2.2, -2.2)` and estimated speed at or below `0.12 m/s`.
- `IDLE`: none of the above.

The intent is rule-based, not learned. LiDAR readings are used by the main controller to select a slower speed when the left/right readings indicate an aisle narrower than `0.45 m`; the rangefinders are not used to build the A* map.

### `planner.py`

Plans robot routes with 8-neighbor A* on a `0.1 m` grid. It blocks approximate rack footprints, the grid boundary, other robots (nominal radius `0.28 m`), and cells within the human clearance radius (`0.8 m`) plus the robot footprint. Diagonal moves are disallowed if either adjacent orthogonal cell is blocked. It also calculates route length and a human-proximity cost used when the scheduler compares tasks.

### `scheduler.py`

Assigns pending jobs using a cost-based auction. The cost combines planned route length, a human-proximity penalty, and task priority. Delivery jobs proceed through `pickup` and `delivery` stages. A detected help request becomes a high-priority `HUMAN_HELP` task; it can preempt a lower-priority delivery assignment. Since robots are fixed single units, the configured shape-morph cost is zero.

When a robot gets within `0.16 m` of its current target, the scheduler advances that task stage. A help request is counted as handled when its assigned robot reaches the help waypoint; the worker then begins the scripted walk to its safe station.

## Run commands

Open PowerShell in this folder, or change to it first:

```powershell
cd C:\Users\User\Documents\FYP\Codes\Final-Year-Project\smorphi_sim
```

Run for 60 simulation seconds with the viewer:

```powershell
python main.py --duration 60 --viewer
```

Run headless:

```powershell
python main.py --duration 60
```

The same options can be passed to `validate_warehouse.py`. Optional `--seed N` controls the repeatable noise sequence in perception. The runtime dependencies are Python, `numpy`, and the `mujoco` Python package.

## Outputs and metrics

Each completed run appends a row to `metrics.csv` in this folder; it does not replace earlier rows. The CSV records:

- simulated duration;
- completed delivery count and deliveries per simulated minute;
- number of completed human-help tasks;
- mean and maximum help-request wait time;
- minimum measured human-to-robot center distance.

The distance metric is sampled at controller updates (`0.1 s` apart), so it is a sampled minimum rather than a continuous-time guarantee. A value above the nominal planner clearance in one run does not prove that all possible runs are collision-free.

## Interpretation and limitations

- This is a coordination and navigation demonstration, not a validated digital twin of the physical Smorphi robot or warehouse.
- The model has 3D geometry and gravity, but the robot and human are moved with planar X/Y velocity actuators. There is no wheel-speed kinematics, motor current model, encoder feedback, battery model, or Arduino firmware integration.
- Robot bodies are not modular and have no shape-changing hinges. Aisle detection changes commanded speed only; it does not cause a robot to morph.
- Human motion is a fixed scenario. The perception layer labels position/velocity conditions; it does not infer intent from cameras or human gestures.
- The worker's return route is scripted and does not replan around robots. Robot A* routes account for the current human and other robot positions, but this does not constitute a general multi-agent collision-avoidance guarantee.
- Pickup and delivery are represented by reaching coordinates. Items, shelves as manipulable objects, and payload capacity are not simulated.
- The help task's goal is a point offset from the worker's detected position. The task completion metric records arrival at that point, not a dialogue or physical assistance action.
- The configured model dimensions and robot mass are simulation assumptions and should be replaced with measured hardware dimensions when those are available.

## File map

| File | Role |
|---|---|
| `warehouse_smorphi.xml` | Active three-robot warehouse and human MuJoCo scene |
| `smorphi.xml` | Standalone one-robot MuJoCo scene; not loaded by `main.py` |
| `main.py` | Simulation setup, scripted scenario, control loop, logging, CLI |
| `perception.py` | Noisy worker state, intent labels, rangefinder reads |
| `planner.py` | Grid A* routing, clearances, aisle-width check |
| `scheduler.py` | Delivery and human-help task assignment and lifecycle |
| `validate_warehouse.py` | Backward-compatible entry point to `main.py` |
| `metrics.csv` | Appended per-run summary records |

