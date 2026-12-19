# Simulation results, 14 December 2026 (development runs, not final)

## Run
    py -3.13 test_social.py
    py -3.13 main.py --duration 60 --seed 7 --allocator auction   # must give 7.848 s wait
    py -3.13 compare.py 1 31

## Seeds 1-30, 180 s, 3 robots, 1 worker
| Method | Mean wait (s) | Intrusion (robot-s in A_h) | Deliveries |
|---|---:|---:|---:|
| nearest | 9.09 | 78.37 | 27.60 |
| proposed (T1) | 12.22 | 79.94 | 27.47 |
| nearest + budget (T2) | 8.97 | 71.72 | 26.97 |
| proposed + budget | 10.84 | 71.88 | 26.47 |

nearest+budget row is from the run with w2=0; w2 does not affect nearest.

## Paired differences against nearest (mean +/- 95%, normal approximation)
| | Seeds 1-30 | Seeds 31-50 |
|---|---|---|
| nearest+budget intrusion (s) | -6.64 +/- 3.22 | -4.69 +/- 4.19 |
| nearest+budget wait (s) | -0.12 +/- 0.15 | +0.67 +/- 0.91 |
| nearest+budget deliveries | -0.63 +/- 0.71 | -0.65 +/- 0.64 |
| proposed wait (s) | +3.13 +/- 1.82 | +2.22 +/- 2.91 |
| proposed intrusion (s) | +1.58 +/- 3.46 | +0.25 +/- 5.34 |

## Reading
- The budget lowers intrusion by about 6-8% with little change in wait.
- Responder selection as specified does not help: it is slower on seeds 1-30
  and intrusion is no lower. Setting w2=0 did not remove the delay
  (+3.33 +/- 1.83 s). The cause is not yet known.

## Changes from the previous code
- random_scenario.py: all robots now start clear of the worker (only the first
  was checked, so others could spawn on top of the worker).
- traffic.py (new): right-of-way, to stop head-on oscillation and blocked goals.
- social.py, scheduler.py, planner.py, main.py: `--allocator proposed` and
  `--budget soft`, including pause at the boundary.

## Limits
- All zone sizes, weights and capacities are provisional, not from literature.
- Pause at the boundary was added after seeing the first comparison. Seeds 31-50
  were run afterwards as a check; the effect there is smaller and near the margin.
- Robots still stall: worst 24 s for nearest, 39 s for proposed+budget
  (not counting waits for the worker or the budget). The 39 s is unexplained.
- Readiness, approach pose and the motion-aware baseline are not implemented.
- The worker's facing direction when standing is assumed (towards the south wall).
- Seeds 101-200 are unused and reserved for final results.
