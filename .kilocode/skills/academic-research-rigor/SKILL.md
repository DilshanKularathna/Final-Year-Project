---
name: academic-research-rigor
description: For algorithms, experiments, and thesis/paper writing (hamap/ & docs): formal mathematical notation, baseline comparisons, explicit evaluation metrics, ablation study structure, no fabrication of results.
---

# Academic Research Rigor Skill

## Scope
Applies to `hamap/` research framework and `docs/` documentation, including any thesis or paper writing.

## Formal Mathematical Notation (Mandatory)
- All algorithms must be described with formal math notation (LaTeX-compatible)
- Define all variables, domains, and ranges explicitly
- Show equations for risk computation, occupancy, fusion, planner cost
- Document assumptions and limitations per equation

## Baseline Comparisons (Mandatory)
- Standard Nav2/ORCA vs HAMAP human-aware adaptation must be compared
- Same world, seeds, and task stream for all baselines
- Report losses and failures honestly (do not hide negative results)

## Explicit Evaluation Metrics (Mandatory)
| Metric | Definition |
|--------|------------|
| Minimum human clearance distance | Min 2D center distance robot–human over run |
| Collision rate | Count of contacts below safety threshold per run |
| Task completion time | Time from task creation to completion |
| Path smoothness | Integrated curvature or jerk along executed path |
| Compute latency | Per-control-step execution time (ms) |

## Ablation Study Structure (MANDATORY)
- Define ablation variables clearly (e.g., with/without keepout, with/without budget)
- Run each ablation with identical seeds and scenario
- Report per-ablation results in table format

## No Fabrication Rule (ZERO TOLERANCE)
- Never fabricate citations, benchmark numbers, or experimental results
- Mark unrun experiments clearly as `[PENDING EXPERIMENT]`
- Report actual results only; do not extrapolate or estimate missing data

## Deliverables Checklist
- [ ] Formal math notation for all algorithms
- [ ] Baseline comparisons included (Nav2/ORCA vs HAMAP)
- [ ] All 5 evaluation metrics defined and measured
- [ ] Ablation study structure documented
- [ ] All experiments marked as run or `[PENDING EXPERIMENT]`
- [ ] No fabricated results
- [ ] `@robotics-review` accuracy check completed
