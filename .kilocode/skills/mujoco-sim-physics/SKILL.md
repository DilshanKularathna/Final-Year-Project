---
name: mujoco-sim-physics
description: Targets smorphi_sim/: physically realistic MuJoCo XML parameters, Gaussian sensor noise, deterministic RNG seeds, zero NaN/penetration explosions in headless rollouts.
---

# MuJoCo Sim Physics Skill

## Scope
Applies to `smorphi_sim/warehouse_smorphi.xml`, `smorphi_sim/smorphi.xml`, and all Python code driving the MuJoCo simulation (`main.py`, `planner.py`, `perception.py`, `random_scenario.py`).

## Physics Requirements (Mandatory)
| Parameter | Requirement |
|-----------|-------------|
| Inertia tensors | Physically realistic for Smorphi chassis (measured or estimated, not placeholders) |
| Friction cones | Realistic wheel/floor contact parameters matching hardware |
| Actuator limits | Torque/velocity limits matching Smorphi motor hardware |
| Sensor noise | Gaussian noise added (existing σ=0.02 in perception.py); no noise-free ideal readings |
| RNG seeds | Deterministic seeds for all experiments; documented per-seed results |

## Verification Gate (MANDATORY)
Before finishing any simulation change:
1. Run headless MuJoCo rollout: `py -3.13 main.py --duration 60 --seed 7 --allocator auction`
2. Confirm zero `NaN` states in any robot/human pose or sensor reading
3. Confirm zero penetration explosions (bodies flying apart, erratic velocities)
4. Confirm scripted check matches `reference_metrics.json` exactly (3 deliveries, 1 help, 7.848 s mean/max wait, 0.900 m min distance)

## Deliverables Checklist
- [ ] Inertia tensors physically realistic (not default placeholders)
- [ ] Friction cones match hardware
- [ ] Actuator torque/velocity limits match Smorphi motors
- [ ] Gaussian sensor noise configured and documented
- [ ] Deterministic RNG seeds used for all experiments
- [ ] Headless rollout runs cleanly (zero NaN, zero penetration explosions)
- [ ] Scripted check matches reference_metrics.json exactly
- [ ] `@robotics-review` audit completed
