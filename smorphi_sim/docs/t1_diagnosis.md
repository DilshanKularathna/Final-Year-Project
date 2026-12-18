# T1 diagnosis and crossing variant

**Status:** development analysis only. Seeds 1–30 and 31–50 were used; seeds 101–200 were not run. All weights and geometric tolerances remain provisional. The avoidable-crossing work is a post hoc design change, retained alongside the original binary term.

## Methods and paired comparisons

The 14 Dec baseline was reproduced before adding the new variant. `compare.py` reports paired mean differences and normal-approximation 95% intervals (`1.96 * SD / sqrt(n)`). Intrusion is computed from realized trajectories; crossing terms are dispatch inputs.

### Control ablations, seeds 1–30

Differences are proposed variant minus nearest, mean ± 95% interval.

| Variant | Wait (s) | Intrusion (robot-s) | Deliveries |
|---|---:|---:|---:|
| `X_binary`, default weights | +3.13 ± 1.82 | +1.58 ± 3.46 | −0.13 ± 0.89 |
| `w2=0, w3=0` diagnostic ablation | +0.27 ± 0.24 | +3.00 ± 2.47 | +0.30 ± 0.60 |
| `w3=0`, default `w2` | +0.74 ± 0.84 | +2.00 ± 3.03 | +0.23 ± 0.57 |

Removing both weighted terms brings wait close to nearest. Removing `X` while retaining default `w2` also removes most of the wait gap; its interval includes zero. Together these results implicate `X` as the main source of the binary variant’s delay. The ablations do not establish a meaningful wait penalty from `w2` alone.

### H1: candidate crossing evidence

At assignment time, among 89 assigned help tasks in the logged default-proposed runs:

| Measure | Result |
|---|---:|
| Every candidate had `X_binary=1` | 40/89 tasks |
| Removing only the weighted crossing term changes the selected robot | 26/89 tasks |
| Mean extra estimated travel in those changed selections | 1.55 s |
| Approach pose inside or on `A_h` | 89/89 tasks |

The 1.55 s is travel-time difference against the winner recomputed without the weighted crossing contribution, holding the other logged cost contributions fixed. It is not realized travel time. On all 89 tasks, the approach pose itself lies in `A_h`, so reaching it requires at least one entry. The `X_binary` term therefore charges an unavoidable final entry in these cases; existing logs do not separate that final segment from avoidable earlier path inside the zone.

### Post hoc `X_avoidable` results

The new variant keeps `X_binary` selectable and default. `X_avoidable` discounts the direct final approach segment and is selected with `--crossing avoidable`. The optional `--crossing avoidable_length` returns the excess in-zone path length plus wrong-entry deviation in metres. These are post hoc alternatives, not literature-derived parameters.

Each cell is the paired difference against the corresponding nearest method (nearest without budget, or nearest with soft budget), mean ± 95% interval.

| Seeds | Proposed crossing | Budget | Wait (s) | Intrusion (robot-s) | Deliveries |
|---|---|---|---:|---:|---:|
| 1–30 | `X_binary` | none | +3.13 ± 1.82 | +1.58 ± 3.46 | −0.13 ± 0.89 |
| 1–30 | `X_avoidable` | none | +0.34 ± 0.25 | +3.24 ± 2.77 | +0.10 ± 0.57 |
| 1–30 | `X_binary` | soft | +1.87 ± 1.24 | +0.16 ± 3.87 | −0.50 ± 0.74 |
| 1–30 | `X_avoidable` | soft | +0.40 ± 0.24 | +0.91 ± 2.69 | +0.03 ± 0.65 |
| 31–50 | `X_binary` | none | +2.22 ± 2.91 | +0.25 ± 5.34 | −1.15 ± 0.98 |
| 31–50 | `X_avoidable` | none | +0.22 ± 2.06 | +0.01 ± 5.77 | −0.85 ± 1.40 |
| 31–50 | `X_binary` | soft | +0.75 ± 2.21 | −2.21 ± 4.99 | −0.80 ± 0.80 |
| 31–50 | `X_avoidable` | soft | −0.01 ± 2.03 | +1.38 ± 3.14 | −0.85 ± 0.82 |

`X_avoidable` matches nearest on wait within these intervals in both seed sets, with and without budget. It does not show a wait or throughput benefit over nearest. The original `X_binary` remains slower in means, most clearly on seeds 1–30. The soft budget still lowers intrusion for the binary method; the avoidable variant’s intrusion difference versus nearest is near zero without budget, and its budget comparison interval includes zero.

## Wait decomposition and reassignment (seeds 1–50)

The decomposition uses completed help tasks only. Movement starts at the first sampled pose more than 0.03 m from the assignment pose. Stall time sums sampled `worker_wait`, `give_way`, and `budget_wait` modes; travel is the remaining assignment-to-arrival time. Means are seconds.

| Method | Completed tasks | Onset→assignment | Assignment→movement | Travel | Stall | Assignment→arrival |
|---|---:|---:|---:|---:|---:|---:|
| nearest | 148 | 0.05 | 0.19 | 6.87 | 1.35 | 8.41 |
| proposed `X_binary` | 147 | 0.05 | 0.19 | 8.37 | 2.16 | 10.73 |
| proposed `X_avoidable` | 148 | 0.05 | 0.18 | 7.23 | 1.29 | 8.71 |
| nearest + soft budget | 148 | 0.05 | 0.18 | 6.88 | 1.55 | 8.61 |
| proposed `X_binary` + soft budget | 148 | 0.05 | 0.19 | 7.99 | 1.86 | 10.05 |
| proposed `X_avoidable` + soft budget | 148 | 0.05 | 0.19 | 7.27 | 1.39 | 8.85 |

No help task was reassigned in the logged runs (zero extra `task_assigned` events per task). This rules out observed assignment churn as the source of the measured gap. One proposed binary task was not completed by the run horizon and is excluded from the decomposition; aggregate wait comparisons count unanswered requests through the run end.

## Long stationary stalls

The reported stationary-stretch metric is not the same as time spent in an explicit pause mode. The longest 39.2 s stretch in the seeds 1–30 comparison was seed 28, `proposed+budget`, robot `r2_single`, assigned `random_delivery_26`, at approximately `(-0.05, -1.20)`, from 124.82 to 163.98 s. Its goal was `(-0.4, -1.1)`. Repeated no-path events and contemporaneous robot poses show the goal cell blocked by another robot under the planner’s `other_robot_radius` clearance rule. The robot was in `drive` mode, not `budget_wait`; this was an A* goal-clearance failure with repeated move-aside/retry behavior, not a soft-budget pause.

The 24.1 s nearest stretch in the seeds 31–50 comparison was seed 35, `r3_single`, assigned `random_delivery_30`, near `(1.06, -1.18)` from 155.88 to the 180 s run end. Its pickup goal `(1.2, -1.1)` was within another robot’s clearance radius in the contemporaneous snapshot; repeated no-path records support the same A* robot-clearance cause. `give_way` was also active during part of the interval, so its contribution to elapsed stationary time cannot be separated from the blocked goal with current sampling.

The older 24 s nearest stall was not reproduced in seeds 1–30; the 24.1 s evidence above is from seed 35. The 39.2 s stall was reproduced in seed 28. No evidence attributes either long stretch to the budget pause rule.

## Hypothesis conclusions

| Hypothesis | Finding | Evidence / effect |
|---|---|---|
| H1 crossing term selects farther responder | Supported for `X_binary` | 26/89 assignments change when only its weighted contribution is removed; mean extra estimated travel 1.55 s. `X_avoidable` reduces wait difference from +3.13 to +0.34 s on seeds 1–30. |
| H2 reassignment churn | Not observed | Zero reassignments in logged completed help tasks. |
| H3 different approach pose/path | Different approach pose not observed; path clearance contributes to unrelated long stalls | Nearest and proposed use the same stored help goal. Proposed candidate scoring plans with a fallback that drops other-robot obstacles if the first plan fails; the execution planner does not. Frequency/effect of that candidate-vs-execution path difference was not separately quantified. |
| H4 traffic/budget stalls | Not the cause of the 39.2 s stretch | It is dominated by repeated A* no-path at a robot-blocked goal, with `drive` mode. Traffic yielding overlaps the 24.1 s nearest stall, but its separate effect is unestablished. |
| H5 task ordering/preemption | Not established as a material cause | Assignment happens promptly (mean onset→assignment 0.05 s); travel dominates the binary wait gap. Preemption ablation does not remove all residual differences, but no separate starvation effect was quantified. |

**Conclusion:** Original `X_binary` hurts mean wait relative to nearest on both seed sets and provides no intrusion benefit without budget. The post hoc `X_avoidable` version matches nearest within the reported intervals, but does not demonstrate that T1 helps. The soft budget reduces intrusion for binary T1, while results for the avoidable variant are statistically inconclusive on intrusion and show no wait advantage. No further cost, budget, or metric changes were made.

## Reproducibility artifacts

Comparison summaries and run logs are under `results/`, including `comparison_seeds_1_30.json` and `comparison_seeds_31_50.json`. The Kilo worktree was not merged or modified.
