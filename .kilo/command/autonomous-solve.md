---
description: Frontier-grade autonomous engineering pipeline with strict verification gates
agent: code
model: kilo-auto/free
steps: 30
skills:
  - software-systems-architect
  - electrical-hardware-engineer
  - embedded-firmware-rtos
  - mujoco-sim-physics
  - academic-research-rigor
  - adversarial-verification-gate
---

# /autonomous-solve — Autonomous Engineering Pipeline

Frontier-grade autonomous engineering system. Every task runs through 4 phases with strict verification gates. Zero source edits proceed without passing all gates.

## Phase 1 — Spec & Math (Read-Only)
1. **`@explore` maps relevant files** — Return file paths, line counts, and brief descriptions of all modules in the target area (`smorphi_sim/`, `multi_robot_platformio/`, `hamap/`, or `docs/`).
2. **Read `docs/MEMORY.md`** — Load pinouts, packet formats, MuJoCo constants, and validated invariants into context before any design decision.
3. **Plan logic defines:**
   - Exact interface contracts (field names, types, byte layouts) for sim ↔ Pi ↔ ESP32
   - Acceptance metrics: min human clearance, collision rate, task completion time, path smoothness, compute latency
   - Stage 0 gates: no time < 0.5 m, no stuck robot ≥ 10 s, ≥ 2 robots busy at > 50 % of help requests, another robot within 1.2 m in > 50 % of intervals

## Phase 2 — Parallel Build (Implementation)
Spawn `@sim-specialist` and `@firmware-specialist` in parallel via the `task` tool:

**@sim-specialist** (model: `google/gemini-4-hydrogen`) — `smorphi_sim/` + `hamap/`:
- MuJoCo XML physics: inertia tensors, friction cones, actuator torque/velocity limits
- Python: `main.py`, `planner.py`, `scheduler.py`, `perception.py`, `random_scenario.py`
- HAMAP research: `hamap/core/`, `hamap/sim/`, `hamap/experiments/`
- Gaussian sensor noise (σ=0.02), deterministic RNG seeds

**@firmware-specialist** (model: `kilo-auto/free`) — `multi_robot_platformio/`:
- ESP32 FreeRTOS tasks: `motor_control`, `encoder_read`, `imu_read`, `microros_agent`, `watchdog`
- 200 ms hardware motor watchdog (mandatory dead-man cutoff)
- Encoder odometry + IMU fusion
- micro-ROS transport (UART 921600 baud / Wi-Fi UDP)
- `platformio.ini` and `src/robotN/` source files

### Provider priorities and fallback (mandatory)
- Planning and simulation reasoning use Google Gemini 4 Hydrogen first. If it errors, stalls, or is rate-limited, retry with `@plan-kilo` or `@sim-specialist-kilo` on Kilo Auto Free.
- Coding, exploration, firmware, and review use Kilo Auto Free first. Use the matching Google fallback for reasoning-heavy tasks if Kilo stalls.
- OpenRouter `-or` agents are the last fallback. If OpenRouter returns `free-models-per-day`, skip all OpenRouter agents until its daily quota resets; do not retry them in a loop.
- Long runs compact automatically at 75% context usage using Google Gemini 4 Hydrogen, pruning old tool output and retaining recent turns. If compaction fails, switch the Compaction Model in Settings to Kilo Auto Free. OpenRouter Nemotron Lightning is a final fallback after its quota resets.

### Automatic failover (mandatory)
- If `@sim-specialist` returns an incomplete stream, truncated response, or rate-limit error, immediately re-dispatch that exact sub-task to `@robotics-review` on Kilo Auto Free; use `@robotics-review-or` only if Kilo fails and OpenRouter quota is available.
- Execution never halts on a provider stream dropout; robotics-review is the designated failover sink for heavy-reasoning workloads.

## Phase 3 — Deterministic Verification Gate (MANDATORY)
Run all three checks. If ANY fails, diagnose and patch automatically, up to 3 retries:

| Check | Command | Pass Criteria |
|-------|---------|---------------|
| Firmware build | `pio run` | 0 errors, 0 warnings |
| Firmware tests | `pio test` | All tests pass (if present) |
| Simulation headless | `py -3.13 main.py --duration 60 --seed 7 --allocator auction` | Matches `reference_metrics.json` exactly: 3 deliveries, 1 help, 7.848 s mean/max wait, 0.900 m min distance |
| Unit tests | `pytest` | All tests pass |

Self-healing loop: on failure, diagnose root cause, apply minimal patch, re-run the failing check. Maximum 3 retries per check. If all 3 retries fail, escalate to `@robotics-review` with full diagnostic context.

## Phase 4 — Hostile Cross-Model Audit (MANDATORY)
Run `@robotics-review` (Kilo Auto Free, read-only) on **all modified files**; if it fails, use `@robotics-review-google`, then `@robotics-review-or` only when OpenRouter quota is available:

```
> task tool: robotics-review -- "Audit the full diff for: (1) human-proximity fail-safes (0.92 m clearance, 0.5 m emergency stop, ≤200 ms dead-man cutoff, ≤500 ms Pi pose loss stop); (2) cross-domain packet byte-alignment (sim JSONL fields ↔ Pi perception ↔ ESP32 serial/Wi-Fi structs); (3) EE pinout rules (strapping pins 0/2/12/15 safe, ADC1 vs ADC2 Wi-Fi conflict, 3.3V/5V level shifting, common ground); (4) thesis reproducibility (deterministic seeds, [PENDING EXPERIMENT] markers, no fabricated results). Report findings with severity: CRITICAL|MAJOR|MINOR."
```

- Fix any CRITICAL/MAJOR issues and return to Phase 3.
- Update `docs/MEMORY.md` with any new pinouts, schemas, or constants discovered or changed.
- Update `docs/EXPERIMENT_LOG.md` with benchmark results (mark unrun as `[PENDING EXPERIMENT]`).

## Success Criteria
All of the following must be true before concluding:
- [ ] Phase 1 contracts documented
- [ ] Phase 2 parallel implementation complete
- [ ] Phase 3 all verification checks pass (within 3 retries)
- [ ] Phase 4 audit has zero CRITICAL/MAJOR findings
- [ ] `docs/MEMORY.md` updated with all new constants/pinouts/schemas
- [ ] `docs/EXPERIMENT_LOG.md` updated with run results

## Usage
```
/autonomous-solve "Add dynamic human trajectory replanning with ESP32 emergency stop"
/autonomous-solve "Fix seed-7 nearest stuck robot on random_delivery_23"
/autonomous-solve "Implement ESP32 200 ms dead-man motor watchdog"
```
