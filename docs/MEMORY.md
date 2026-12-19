# docs/MEMORY.md — Single Source of Truth

**Purpose:** Single source of truth for hardware pinouts, ESP32↔Pi packet formats, MuJoCo world constants, and validated invariants. Updated by the Lead Orchestrator after every task that changes pinouts, schemas, or constants. Read-first by every agent session.

---

## 1. Hardware Pinouts (multi_robot_platformio/)

| GPIO | Function | Pull State | Boot-Strapping Safe? | Notes |
|------|----------|------------|----------------------|-------|
| GPIO 0 | — | — | **NO** (HIGH at boot) | Strapping pin |
| GPIO 2 | — | — | **NO** (HIGH at boot) | Strapping pin |
| GPIO 12 | — | — | **NO** (LOW at boot) | Strapping pin |
| GPIO 15 | — | — | **NO** (LOW at boot) | Strapping pin |
| ADC1 pins | — | — | YES | Safe with Wi-Fi |
| ADC2 pins | — | — | NO | Wi-Fi conflict |

Planned hardware interface (not yet implemented in source):
- Motor L PWM: GPIO 18
- Motor R PWM: GPIO 19
- Encoder L A/B: GPIO 34/35
- Encoder R A/B: GPIO 36/39
- I2C (IMU): GPIO 21/22
- UART (micro-ROS to Pi): GPIO 1/3, 921600 baud

ESP32 environments (platformio.ini): robot1 (ESP32, COM5), robot2 (ESP32-S3, COM6), robot3 (ESP32, COM7), robot4 (ESP32, COM8). Framework: Arduino. lib_deps: ArduinoJson ^7.0.0.

---

## 2. ESP32↔Pi Packet Formats

**Status:** Not yet implemented in source. micro-ROS transport planned over UART 921600 baud (or Wi-Fi UDP).

Planned ROS 2 topic contracts:
| Topic | Type | Direction | Rate |
|-------|------|-----------|------|
| `/cmd_vel` | geometry_msgs/Twist | Sub (ESP32) | ≤ 50 Hz |
| `/odom` | nav_msgs/Odometry | Pub (ESP32) | 50 Hz |
| `/imu/data` | sensor_msgs/Imu | Pub (ESP32) | 100 Hz |
| `/joint_states` | sensor_msgs/JointState | Pub (ESP32) | 50 Hz |
| `/esp32/heartbeat` | std_msgs/Bool | Pub (ESP32) | 1 Hz |

**Invariant:** Packet structs must match sim message fields byte-for-byte across sim ↔ Pi ↔ ESP32. Any field name/type change requires updating all three domains.

---

## 3. MuJoCo World Constants (smorphi_sim/)

Source: `smorphi_sim/planner.py`, `smorphi_sim/perception.py`, `smorphi_sim/main.py`, `smorphi_sim/warehouse_smorphi.xml`

| Constant | Value | Source |
|----------|-------|--------|
| Grid resolution | 0.1 m | planner.py `resolution` |
| World bounds | −3.7 to 3.7 m | planner.py `world_min`/`world_max` |
| Grid size | 75 × 75 cells | planner.py |
| Robot radius | √2 × 0.085 ≈ 0.12 m | planner.py `robot_radius` |
| Human safety radius | 0.8 m | planner.py `human_safety_radius` |
| Planner clearance | 0.92 m | human + robot radius |
| Other robot radius | 0.28 m | planner.py `other_robot_radius` |
| Robot cruise speed | 0.65 m/s | main.py `ROBOT_CRUISE_SPEED` |
| Robot aisle speed | 0.30 m/s | main.py `ROBOT_AISLE_SPEED` |
| Control period | 0.1 s | main.py `CONTROL_PERIOD` |
| Human speed | 0.45 m/s | random_scenario.py `worker_speed_mps` |
| Perception noise σ | 0.02 | perception.py `sigma` |
| Perception seed | 7 | perception.py default |
| Replan interval | 0.4 s | main.py `next_replan` |
| Narrow aisle threshold | 0.45 m | planner.py `is_narrow_aisle` |
| Robot width | 0.17 m | planner.py `aisle_width` |
| Static rack rectangles | (−2.2,−0.2,0.25,0.95), (−2.2,−0.2,−0.77,−0.07), (1.4,2.2,0.0,2.4) | planner.py `static_rectangles` |
| Robot names | r1_single, r2_single, r3_single | main.py `ROBOT_NAMES` |
| Human body | human_worker | perception.py |
| Sensor type | rangefinder (front/left/right, 3 m cutoff) | SIMULATION_OVERVIEW.md |
| Physics timestep | 0.002 s | SIMULATION_OVERVIEW.md |
| Warehouse size | 8 m × 8 m walled | SIMULATION_OVERVIEW.md |

---

## 4. Validated Invariants

### Stage 0 targets (must pass before Stage 1)
| Invariant | Threshold | Source |
|-----------|-----------|--------|
| Time < 0.5 m robot–human distance | 0.0 s | PROGRESS.md / check_stage0.py |
| Stuck robot (same task ≥ 10 s, displacement ≤ 0.2 m) | 0 runs | PROGRESS.md / check_stage0.py |
| ≥ 2 robots busy at > 50 % of help requests | PASS | check_stage0.py |
| Another robot within 1.2 m in > 50 % of request intervals | PASS | check_stage0.py |
| allocator_results.csv match (deliveries & mean wait) | YES | check_stage0.py |

### Scripted check (seed 7, auction, 60 s) — must match exactly
| Metric | Value |
|--------|-------|
| Deliveries | 3 |
| Help requests | 1 |
| Mean wait | 7.848 s |
| Max wait | 7.848 s |
| Min distance | 0.900 m |

### Safety-critical limits
| Limit | Value | Source |
|-------|-------|--------|
| Dead-man motor cutoff | ≤ 200 ms | electrical-hardware-engineer skill |
| Pi pose loss → robot stop | ≤ 500 ms | adversarial-verification-gate skill |
| Obstacle detection → speed reduction | ≤ 0.1 s (1 control period) | adversarial-verification-gate skill |
| Watchdog check interval | 50 ms | embedded-firmware-rtos skill |

### Current known issue (not yet fixed)
- Seed 7 nearest: r3_single stuck on `random_delivery_23` for ~33 s at position [−1.96, −1.15], goal [−0.4, −1.1], A* returns `no_path` with `start_block_reasons: []`, max displacement 0.078 m.

---

## 5. Change Log

| Date | Change | Author |
|------|--------|--------|
| 2026-12-16 | Initial MEMORY.md created from repo scan | Lead Orchestrator |

---

## Agent operating rules
- Subagent reliability: if a subagent errors, returns nothing, or hits its step limit without finishing, re-spawn it once with a narrower task and the same inputs. If it fails again, run the task with @sim-specialist's duties on @sim-fallback and note the failover in docs/EXPERIMENT_LOG.md.
- Never report a step as done unless its verification command ran and passed.
- Run at most one Gemini subagent at a time; never alongside a manual plan session.
- Subagents write findings to docs/EXPERIMENT_LOG.md as they go, so a re-spawned agent can resume.

## Fallback rules
- If a subagent returns nothing, errors, or shows no output for 45 s, or has not started responding within 20 s, retry once on its "-or" twin with the same inputs and the same task. Do not retry on the same model.
- If the twin also fails, stop and report which step failed and why. Never report a step as done unless its verification command ran and passed.
- robotics-review-or stays read-only. Never route an edit task to it.
- Log every failover (agent, reason, which model answered) in docs/EXPERIMENT_LOG.md.
- Run at most one Gemini-route call at a time.
- Free OpenRouter models are rate-limited. If a twin returns a 429 or "rate limit" error, wait 30 s and retry once, then report instead of looping.
