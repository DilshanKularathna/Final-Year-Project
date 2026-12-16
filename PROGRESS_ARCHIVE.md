# Archived progress history

Historical notes below are retained for traceability. The Stage 0 status and newest runs are in PROGRESS.md; all earlier pilot batches are superseded by the Stage 0 two-row batch recorded there.

---

# Simulation Allocator Progress



## Seed-4 delivery stall and clearance diagnosis

Diagnosis only; no source code was changed for this review. The latest 180 s seed-4 nearest log completes eight deliveries, with the last completion (`random_delivery_7`) at **79.228 s**. No delivery completes after that.

At 64.3-64.5 s, `r1_single` is stationary at `(0.60, -1.82)` on `random_delivery_9/pickup`, target `(1.2, -1.9)`, while `r2_single` is stationary at `(1.31, -1.79)` on `random_delivery_4/delivery`, target `(0.4, -1.9)`. The target cells are occupied by the other robot: r2 is only about 0.16 m from r1's pickup, and r1 is about 0.21 m from r2's delivery. Replaying the logged poses through A* returns no path for either robot. The control loop responds to an empty plan with zero velocity and retries the same blocked plan; it has no deadlock recovery.

`r3_single` is still moving on `random_delivery_7/delivery` at 70 s and completes it at 79.228 s. It is then assigned `random_delivery_11/pickup`; after brief movement and the request-2 help interruption, it becomes stationary around `(1.80, -1.78)` from 108.4-135.0 s, with the pickup target `(1.2, -1.9)` blocked by r2. Request 3 interrupts it again. After the help completes, it receives `random_delivery_29/delivery` and is stationary from 142.3 s to run end around `(1.90, -1.77)`, with target `(0.4, -1.9)` blocked by r1. At 180 s, r1 remains on delivery 9 pickup at `(0.60,-1.82)`, r2 on delivery 4 delivery at `(1.31,-1.79)`, and r3 on delivery 29 delivery at `(1.90,-1.77)`; all three have active tasks but A* returns no path.

Auction on seed 4 has the same kind of early standstill: r1 on delivery 1 delivery and r3 on delivery 3 delivery are stationary from about 16.3-47.7 s, and r2 is stationary on delivery 5 from 20.8-49.0 s. At request 1, auction assigns help to r1 (nearest assigns it to r3); that assignment change breaks the early blockage, and delivery completions resume. Auction completes 34 deliveries, with its last at 173.38 s. It still has two stationary active-task episodes near run end (r2 delivery 36 and r3 delivery 34, starting about 156 s).

The repeated cause is task traffic converging on the single row of work spots at `y=-1.9`. Robots stop on that row and occupy other robots' pickup/dropoff target cells. The nearest allocator also assigns by straight-line distance without checking route feasibility. Across all latest runs, a scan for unchanged task and pose (less than 0.002 m movement per 0.1 s) for at least 10 s found these episodes; an A* replay at each episode midpoint returned no path:

| Allocator | Seed | Stationary active-task episodes (>10 s) |
|---|---:|---|
| auction | 1 | r2 delivery 36 (156.1-180 s); r3 delivery 34 (156.3-180 s) |
| auction | 2 | r1 delivery 51 (161.5-180); r2 delivery 43 (159.4-180) |
| auction | 3 | r1 delivery 6 (39.4-89.5); r3 delivery 7 (39.0-92.4) |
| auction | 4 | r1 delivery 1 (16.3-47.2 s); r2 delivery 5 (20.8-49.0 s); r3 delivery 3 (16.6-47.7 s) |
| auction | 5 | r2 delivery 11 (56.8-90.2); r3 delivery 12 (56.8-91.4) |
| auction | 6 | r1 delivery 20 (121.3-137.8); r3 delivery 23 (126.6-138.6) |
| auction | 9 | r1 delivery 19 (108.3-135.9); r2 delivery 22 (102.6-134.5) |
| nearest | 2 | r1 delivery 20 (113-180); r2 delivery 42 (152.5-180); r3 delivery 24 (113.5-180) |
| nearest | 3 | r1 delivery 6 (39.4-89.5); r2 delivery 4 (75.3-93.2); r3 delivery 7 (39.0-92.4) |
| nearest | 4 | r1 delivery 1 (16.3-48.6), delivery 9 (64.3-180); r2 delivery 5 (20.8-49.0), delivery 4 (64.5-180); r3 delivery 3 (16.6-47.2), delivery 11 (108.4-135.0), delivery 29 (142.3-180) |
| nearest | 5 | r1 delivery 7 (32.9-47.8), delivery 36 (169.3-180); r2 delivery 35 (169-180); r3 delivery 6 (30.8-48.4), delivery 32 (168-180) |
| nearest | 9 | r1 delivery 9 (66.9-91.9), delivery 13 (110.6-136.6); r2 delivery 11 (68-92.9, 94.5-135.6); r3 delivery 12 (82.6-92.9, 102.6-134.5) |

No >10 s stationary active-task episode was found in the other listed runs: auction seeds 7, 8, 10; nearest seeds 1, 6, 7, 8, 10. This scan counts active-task no-progress as a stall; robots idle at their parking points are excluded.

### Duration below 0.92 m by run

Duration is sampled at the 0.1 s control interval when the closest of the three robot centers is below 0.92 m. The split is worker standing / walking. `D` means the nearest robot at the run minimum had a delivery task; `H` means it had a help task. These are floor-plane center distances, not registered physical contact.

| Seed | Auction min (m) | Auction time <0.92 m (s; stand/walk) | Nearest min (m) | Nearest time <0.92 m (s; stand/walk) |
|---:|---:|---:|---:|---:|
| 1 | 0.966 D | 0.0 (0.0/0.0) | 0.933 D | 0.0 (0.0/0.0) |
| 2 | 0.963 H | 0.0 (0.0/0.0) | 0.978 H | 0.0 (0.0/0.0) |
| 3 | 0.945 D | 0.0 (0.0/0.0) | 0.935 D | 0.0 (0.0/0.0) |
| 4 | 0.685 D | 4.6 (0.0/4.6) | 0.594 D | 4.7 (2.2/2.5) |
| 5 | 0.904 H | 0.5 (0.0/0.5) | 0.929 H | 0.0 (0.0/0.0) |
| 6 | 0.829 D | 1.0 (0.2/0.8) | 0.951 H | 0.0 (0.0/0.0) |
| 7 | 0.901 D | 0.9 (0.3/0.6) | 0.979 H | 0.0 (0.0/0.0) |
| 8 | 0.919 H | 0.1 (0.1/0.0) | 0.583 D | 3.6 (0.0/3.6) |
| 9 | 0.912 H | 0.2 (0.2/0.0) | 0.964 H | 0.0 (0.0/0.0) |
| 10 | 0.941 H | 0.0 (0.0/0.0) | 0.961 D | 0.0 (0.0/0.0) |

The nonzero durations coincide with delivery routes using the work-spot row close to the worker route, or a help robot approaching its offset goal. Seed 4 nearest is the largest case: 4.7 s under 0.92 m, split across standing and walking. Seed 8 nearest's 0.583 m minimum is a delivery robot passing the worker while it walks. The clearance miss is consistent with the nearby work geometry and the same no-path/replan behavior; the logged controller has no separate continuous-distance enforcement.

**Smallest fix:** add a no-path recovery for an assigned robot: when its goal is blocked by another robot for a short timeout, move that blocker to a clear side/staging point and retry the task route. The current zero-velocity retry leaves all robots on the shared work-spot row indefinitely. No fix was applied during this diagnosis.

## Continuous-delivery 180-second batch (latest)

**Backup first:** `smorphi_sim/backups/pre_continuous_deliveries_20261213_1300.zip` contains the pre-edit `main.py`, `random_scenario.py`, `scheduler.py`, and `PROGRESS.md`.

Random-only changes: seeded exponential delivery arrivals (mean inter-arrival 4.5 s) run through 180 s; work spots lie along `y=-1.9`, near the worker route at `y=-3`; and delivery tasks are injected at their arrival times. While the worker is walking, robots within 1.15 m of the full aisle corridor step sideways and clear it. While the worker is standing, this aisle-yield rule is disabled and the planner uses its existing 0.92 m human-clearance radius. Scripted code is unchanged. No `A_h`, readiness, or budget logic was added.

**Requested target checks first:**

- At least two robots were busy at 29 of 30 help requests for each allocator (target: a majority of requests). The only exceptions were request 2, seed 10: zero busy for auction and one busy for nearest.
- A non-responder came within 1.2 m in 28/30 auction request intervals and 26/30 nearest intervals (target: at least 15/30 per allocator). An interval runs from one help request to the next, or to run end; the responder is the robot assigned that specific help task.
- No sampled time was below 0.5 m in any run. The closest sample was 0.583 m (nearest, seed 8).

Some samples fell below the 0.92 m clearance condition despite passing the requested 0.5 m floor. The minimum while the worker stood was 0.594 m (nearest, seed 4); the overall minimum was 0.583 m while walking (nearest, seed 8). The planner's sampled-grid clearance and walking-only corridor rule did not maintain 0.92 m in every logged sample. This is recorded as a limitation; no further tuning was done.

**Other run metrics:** help is completed / unanswered; wait is mean completed help wait. Robot-seconds and maximum count are within 1.2 m.

| Seed | Allocator | Help done / unanswered | Mean wait (s) | Deliveries | Min distance (m) | Robot-s (<=1.2 m) | Max robots (<=1.2 m) |
|---:|---|---:|---:|---:|---:|---:|---:|
| 1 | auction | 3 / 0 | 3.821 | 33 | 0.966 | 28.8 | 2 |
| 1 | nearest | 3 / 0 | 3.972 | 39 | 0.933 | 29.7 | 2 |
| 2 | auction | 3 / 0 | 3.027 | 42 | 0.963 | 27.5 | 1 |
| 2 | nearest | 3 / 0 | 3.594 | 28 | 0.978 | 21.1 | 2 |
| 3 | auction | 3 / 0 | 12.647 | 32 | 0.945 | 33.6 | 2 |
| 3 | nearest | 3 / 0 | 12.880 | 31 | 0.935 | 30.7 | 3 |
| 4 | auction | 3 / 0 | 18.492 | 34 | 0.685 | 29.1 | 2 |
| 4 | nearest | 3 / 0 | 2.876 | 8 | 0.594 | 32.0 | 2 |
| 5 | auction | 3 / 0 | 10.072 | 35 | 0.904 | 40.2 | 2 |
| 5 | nearest | 3 / 0 | 9.531 | 33 | 0.929 | 37.2 | 1 |
| 6 | auction | 3 / 0 | 6.296 | 34 | 0.829 | 22.0 | 2 |
| 6 | nearest | 3 / 0 | 3.866 | 38 | 0.951 | 21.8 | 2 |
| 7 | auction | 3 / 0 | 10.444 | 30 | 0.901 | 39.4 | 2 |
| 7 | nearest | 3 / 0 | 4.035 | 31 | 0.979 | 18.3 | 2 |
| 8 | auction | 3 / 0 | 20.330 | 36 | 0.919 | 29.0 | 2 |
| 8 | nearest | 3 / 0 | 5.064 | 35 | 0.583 | 49.9 | 2 |
| 9 | auction | 3 / 0 | 7.135 | 31 | 0.912 | 24.2 | 2 |
| 9 | nearest | 3 / 0 | 2.947 | 29 | 0.964 | 30.4 | 2 |
| 10 | auction | 3 / 0 | 3.628 | 30 | 0.941 | 29.0 | 2 |
| 10 | nearest | 3 / 0 | 3.710 | 32 | 0.961 | 16.6 | 2 |

**Validation:** compilation and generated-spec checks passed for seeds 1?10; all 20 headless runs completed for 180 s. The 60 s scripted auction run still exactly matches the saved reference: 3 deliveries, 1 help, 7.848 s mean/max wait, and 0.900 m minimum. Worker-route separation checks are random-scenario-only.


## Previous 60-second route-separated batch (superseded)

Implemented random-scenario-only coordination in `smorphi_sim/main.py` and `smorphi_sim/random_scenario.py`; the scripted controller and its fixed route are unchanged.

- Idle robots travel to their fixed, seeded-spec parking bays, including after help completion. Robots within 1.15 m of the full south-aisle corridor first step to `(current_x, -1.5)` before heading to their assigned bay; this prevents the route to parking from cutting through the worker lane. The whole corridor is checked, not only the worker's current short segment. A help responder may approach its route-side goal during a seeded worker stop.
- Each of the three request times now has a seeded 6–10 second stop duration. The worker's stop timer starts from the scenario request time, independently of robot arrival. If request stops overlap, the worker remains stopped through the latest seeded stop end time. Worker trajectories match between auction and nearest for all 10 paired seeds.
- Delivery pickup and dropoff points are generated at least 1.1 m from the worker's `y=-3` route. The three parking bays are at `y=-1.5`. Help goals keep the one-metre offset and may lie on the route while the worker is in its seeded request stop.

**Validation:** `py -3.13 -m py_compile main.py random_scenario.py`; generated scenarios checked for all seeds 1–10; reran the 60-second scripted auction reference and compared all recorded metrics; reran all 20 random runs headlessly for 60 seconds. The scripted run exactly matches `reference_metrics.json`: 3 deliveries, 1 help request, 7.848 s mean/max wait, and 0.900 m minimum center distance.

Random distance results below use the minimum robot-to-worker 2D center distance at each 0.1-second control sample. “Time below” is the count of samples under the threshold multiplied by 0.1 s.

| Seed | Auction min (m) | Auction <0.92 m (s) | Auction <0.5 m (s) | Nearest min (m) | Nearest <0.92 m (s) | Nearest <0.5 m (s) |
|---:|---:|---:|---:|---:|---:|---:|
| 1 | 0.889 | 0.3 | 0.0 | 1.034 | 0.0 | 0.0 |
| 2 | 1.024 | 0.0 | 0.0 | 1.022 | 0.0 | 0.0 |
| 3 | 0.963 | 0.0 | 0.0 | 0.963 | 0.0 | 0.0 |
| 4 | 0.953 | 0.0 | 0.0 | 0.955 | 0.0 | 0.0 |
| 5 | 0.961 | 0.0 | 0.0 | 0.961 | 0.0 | 0.0 |
| 6 | 0.952 | 0.0 | 0.0 | 0.940 | 0.0 | 0.0 |
| 7 | 0.980 | 0.0 | 0.0 | 0.980 | 0.0 | 0.0 |
| 8 | 0.971 | 0.0 | 0.0 | 0.971 | 0.0 | 0.0 |
| 9 | 0.931 | 0.0 | 0.0 | 0.931 | 0.0 | 0.0 |
| 10 | 1.011 | 0.0 | 0.0 | 1.011 | 0.0 | 0.0 |

No run has sampled time below 0.5 m. Auction seed 1's 0.889 m minimum (0.3 s below 0.92 m) is a help-task approach during the second request's seeded worker stop; help goals are the stated exception to the route exclusion and the worker is stationary during this interval. All other sampled minima are at least 0.931 m.

## Changes made

- `smorphi_sim/scheduler.py`: Supports `auction` and straight-line `nearest`. Help requests may preempt a lower-priority delivery, which returns to the pending queue. The scheduler logs task creation, assignment, preemption, stage changes, and completion, and imports no MuJoCo module. Existing auction assignment behavior remains unchanged.
- `smorphi_sim/main.py`: Adds `--allocator` and `--scenario scripted|random`; defaults remain `auction` and `scripted`. Each run writes control-step and task-event records to one JSONL file and appends a summary row containing scenario and requested metrics. Existing `metrics.csv` columns remain unchanged.
- `smorphi_sim/random_scenario.py`: Generates repeatable robot starts, worker route and dwell schedule, three delivery tasks, three help-request times, seeded request-stop durations, and off-route parking spots. Delivery endpoints stay clear of the worker route; static position and route reachability are checked before running.
- `.gitignore`: Excludes the pre-change archive directory.
- `smorphi_sim/reference_metrics.json`: Holds the unchanged 60-second, seed-7 legacy metrics reference.
- `smorphi_sim/backups/pre_allocator_20261212.zip`: Pre-change archive. It contains accessible project files and current work; the protected `Sim/.pytest_cache` directory could not be read and is excluded.
- `smorphi_sim/run_logs/`: Contains the run records, including a `scenario_spec` record for each random run. `smorphi_sim/allocator_results.csv` has one row per completed run and now includes `scenario`; previous rows were retained and marked `scripted`.
- `smorphi_sim/metrics.csv`: Its schema is unchanged. It has legacy rows appended for the earlier baseline, scripted checks, and random pilot runs.
- `PROGRESS.md`: Records the request-time allocator diagnosis and all random pilot runs below.

The XML and planner were not changed. Random help requests are scheduled scenario inputs, not readiness detections; no activity-space, readiness, approach-pose, or budget method was added.

## How to run

From `smorphi_sim/`:

```powershell
py -3.13 main.py --duration 60 --seed 7 --allocator auction
py -3.13 main.py --duration 60 --seed 7 --allocator nearest
py -3.13 main.py --duration 60 --seed 1 --allocator auction --scenario random
py -3.13 main.py --duration 60 --seed 1 --allocator nearest --scenario random
```

Both options are optional: allocator defaults to `auction`, scenario defaults to `scripted`. Each run appends to `metrics.csv` and `allocator_results.csv`, and creates one JSONL log in `run_logs/`.

## Step 1: 60-second request-time diagnosis

No project files were changed during this diagnosis. Both 60-second logs show the same help request at `10.618000000000215 s`. At that instant the worker center was `(1.968, -1.986)` and the existing help goal was `(0.968, -1.986)`. The table uses exact logged robot positions, the seeded perception sample for the planner’s human-clearance calculation, and the existing A* planner.

| Robot | Straight-line distance to help goal (m) | A* route length (m) | Path safety cost | Morph term | Priority term | Counterfactual current auction score |
|---|---:|---:|---:|---:|---:|---:|
| `r1_single` | 0.685 | 0.806 | 1.513 | 0 | -20 | -17.680 |
| `r2_single` | 3.626 | 4.207 | 1.513 | 0 | -20 | -14.279 |
| `r3_single` | 1.867 | 2.848 | 1.726 | 0 | -20 | -15.426 |

The existing auction score is `route length + path safety + morph cost - 2 × task priority`; the help priority is 10. It does not include the thesis `T_preempt` or `X(i,h)` terms. These candidate scores are a replay of the existing cost calculation, not scores that the auction actually compared across all robots.

Nearest chose `r1_single` because it was closest in a straight line. Auction chose `r3_single` because, when all robots are busy, it preempts a delivery by lowest task priority before computing bids. All three deliveries had priority 1. The auction’s assignment insertion order was r3, r1, r2, so the tied priority selected r3; it then bid only with that freed robot. This looks like a bug in urgent-task dispatch: the auction skipped r1’s lower cost (`-17.680` versus r3’s `-15.426`). The existing auction behavior was left unchanged for this task.

## Scripted scenario check

The new default `scripted` path was run headlessly for 60 seconds with seed 7. Its legacy metrics exactly matched the saved unchanged-code reference: 3 deliveries, 3.0 deliveries/min, 1 help request handled, mean and maximum help wait of 7.848 s, and minimum center distance 0.9 m. No longer-duration run was needed for the scripted scenario.

## Earlier 60-second outcome table (superseded by the 180-second batch)

The final generator samples static-map-reachable robot starts and tasks, keeps delivery endpoints off the south-aisle worker route, and supplies three fixed parking bays plus seeded request-stop durations. Worker movement remains a deterministic function of the seed and does not depend on allocator or robot arrival. The worker follows the south-aisle route at 0.45 m/s with seeded waypoint dwells and seeded fixed request stops.

The final batch uses the random-only route separation described above. Worker waypoint dwells remain seeded at 2-6 seconds, and each of the three seeded help times has an independent seeded stop duration. For each seed, auction and nearest had matching scenario specs, request times, and worker trajectories. Static route validation passed for seeds 1-10, and all 20 processes completed. The table below replaces the original pilot outcome table; original close-distance findings are retained only in the historical section.

| Seed | Allocator | Help completed / unanswered (of 3) | Mean completed wait (s) | Deliveries | Robot-seconds within 1.2 m | Max robots within 1.2 m |
|---:|---|---|---:|---:|---:|---:|---:|
| 1 | auction | 3 / 0 | 11.137 | 3 | 9.6 | 2 |
| 1 | nearest | 3 / 0 | 10.137 | 3 | 2.4 | 1 |
| 2 | auction | 2 / 1 | 11.675 | 3 | 3.8 | 1 |
| 2 | nearest | 2 / 1 | 13.025 | 3 | 3.8 | 1 |
| 3 | auction | 3 / 0 | 4.283 | 3 | 8.1 | 1 |
| 3 | nearest | 3 / 0 | 4.283 | 3 | 8.1 | 1 |
| 4 | auction | 3 / 0 | 9.112 | 3 | 7.3 | 1 |
| 4 | nearest | 3 / 0 | 5.383 | 3 | 12.8 | 1 |
| 5 | auction | 2 / 1 | 25.495 | 3 | 6.2 | 1 |
| 5 | nearest | 3 / 0 | 13.670 | 3 | 11.0 | 1 |
| 6 | auction | 3 / 0 | 9.365 | 3 | 7.5 | 1 |
| 6 | nearest | 3 / 0 | 9.432 | 3 | 12.0 | 1 |
| 7 | auction | 3 / 0 | 9.004 | 3 | 3.6 | 1 |
| 7 | nearest | 3 / 0 | 9.004 | 3 | 3.6 | 1 |
| 8 | auction | 3 / 0 | 4.658 | 3 | 7.7 | 1 |
| 8 | nearest | 3 / 0 | 4.658 | 3 | 7.7 | 1 |
| 9 | auction | 3 / 0 | 4.552 | 3 | 8.3 | 1 |
| 9 | nearest | 3 / 0 | 4.552 | 3 | 8.3 | 1 |
| 10 | auction | 3 / 0 | 4.224 | 3 | 6.1 | 1 |
| 10 | nearest | 3 / 0 | 4.224 | 3 | 6.1 | 1 |

### Robots busy at each help request

“Busy” means already assigned a task immediately before that request was created. Each triplet is request 1 / 2 / 3. Across all 60 request instances, 30 had no busy robots, 24 had one, and 6 had two; none had all three busy.

| Seed | Auction busy at requests | Nearest busy at requests |
|---:|---:|---:|
| 1 | 2 / 1 / 0 | 2 / 1 / 0 |
| 2 | 1 / 1 / 0 | 1 / 1 / 0 |
| 3 | 2 / 0 / 0 | 2 / 0 / 0 |
| 4 | 1 / 1 / 0 | 1 / 0 / 0 |
| 5 | 1 / 1 / 2 | 1 / 1 / 1 |
| 6 | 2 / 1 / 0 | 0 / 1 / 0 |
| 7 | 1 / 1 / 0 | 1 / 1 / 0 |
| 8 | 0 / 0 / 0 | 0 / 0 / 0 |
| 9 | 1 / 0 / 0 | 1 / 0 / 0 |
| 10 | 1 / 0 / 0 | 1 / 0 / 0 |

### Non-responder proximity during each request interval

For each request, the interval runs from its creation to the next request (or run end). A non-responder is a robot other than the one assigned that request. The controller does not log an explicit aside/parking mode, so those labels are inferred from the active task and whether the robot is inside the code's corridor-yield band. Across the 60 intervals, a non-responder came within 1.2 m in two intervals, totaling 5.6 robot-seconds: auction seed 1 request 2 (5.1 s, `r1_single`, still assigned the previous help task) and auction seed 2 request 2 (0.5 s, `r1_single`, idle). Split by worker state, that is 5.6 robot-seconds while standing and 0.0 while walking. Split by inferred robot mode, it is 5.6 robot-seconds moving aside, 0.0 delivering, and 0.0 parking.

Delivery traffic can approach the standing worker and be required to yield at the corridor edge: in seed 5, the delivery-assigned `r3_single` starts 0.961 m from the stationary worker in both allocators, then moves aside. That accounts for 1.4 robot-seconds per allocator inside 1.2 m while the worker is standing, all in corridor-yield state. No delivery-task movement within 1.2 m was classified as normal delivery travel; the corridor rule takes precedence and diverts it aside. Delivery pickup and dropoff points are at least 1.1 m from the route, but travel to them can approach the corridor and trigger yielding.

Shared request times by seed (seconds):

| Seed | Request times |
|---:|---|
| 1 | 17.063, 30.076, 44.018 |
| 2 | 16.241, 31.905, 47.103 |
| 3 | 12.849, 32.309, 47.290 |
| 4 | 13.254, 30.833, 42.942 |
| 5 | 15.416, 30.425, 42.942 |
| 6 | 13.846, 32.464, 45.301 |
| 7 | 14.921, 28.419, 45.849 |
| 8 | 16.131, 29.814, 46.169 |
| 9 | 12.911, 32.359, 43.135 |
| 10 | 12.526, 29.860, 47.391 |

Historical baseline note: the original, pre-separation pilot had a minimum 2D robot-worker center distance below 0.1 m in 17 of 20 runs. That figure does not describe the final batch below. The logs contain no contact counter, and 2D center distance alone does not establish physical contact.

## Initial random-pilot close-distance diagnosis (historical; superseded)

This section describes the original, unmodified random pilot. Its close-distance findings and interpretations are historical and are superseded by the route-separation results at the beginning of this file.

- All 17 sub-0.1 m minima occur on the random worker's repeated south-aisle traversal at `y ≈ -3.0`, when the worker moves past a robot that is stopped. Finite differences of adjacent 0.1-second logged positions show worker speed about `0.45 m/s` and robot speed `0` at the minima in all 17 cases. The worker is the one moving into the robot; the robot does not yield. In 15 cases the nearest robot has no task. In the other two, nearest's robot has a `HUMAN_HELP` task but is stationary while the worker passes.

| Seed | Auction: minimum, time, robot | Nearest: minimum, time, robot |
|---:|---|---|
| 1 | 0.009 m, 47.2 s, `r3_single` | 0.009 m, 47.2 s, `r3_single` (help task) |
| 2 | 0.022 m, 50.4 s, `r2_single` | 0.020 m, 50.4 s, `r3_single` |
| 3 | 0.010 m, 38.6 s, `r1_single` | 0.010 m, 38.6 s, `r1_single` |
| 4 | 0.005 m, 47.9 s, `r1_single` | 0.006 m, 47.9 s, `r2_single` |
| 5 | 0.276 m, 59.0 s, `r1_single` | 0.025 m, 53.3 s, `r3_single` |
| 6 | 0.022 m, 56.8 s, `r2_single` | 0.009 m, 57.1 s, `r2_single` |
| 7 | 0.012 m, 48.3 s, `r1_single` | 0.012 m, 48.3 s, `r1_single` |
| 8 | 0.007 m, 47.9 s, `r2_single` | 0.081 m, 48.1 s, `r3_single` |
| 9 | 0.075 m, 50.3 s, `r3_single` | 0.005 m, 44.1 s, `r2_single` (help task) |
| 10 | 0.258 m, 44.0 s, `r2_single` | 0.242 m, 44.0 s, `r3_single` |

The random worker controller in `main.py` follows its waypoint cycle at fixed speed and never observes robot positions for yielding or avoidance. The planner does account for the worker's current location: it blocks cells within `human_safety_radius + robot_radius` (about 0.92 m), and `main.py` recomputes each active route every 0.4 s against the latest worker position. This is only a planning-time constraint. It does not replan immediately when the worker moves, apply an emergency stop between replans, or protect a stationary robot with no task. A currently blocked/no-path route makes an active robot stop, but there is no worker response to that stop or robot presence.

Goal overlap contributes to the exposure. Random help goals are fixed at `(worker_x - 1 m, worker_y)` when each request is created; the random worker's `y=-3 m` south-aisle route therefore puts help goals directly on that route. Random delivery pickup/dropoff points are sampled across the free grid, including near the south aisle (for example seed 1 delivery 3 uses `(2.4,-2.8)` and `(-0.4,-2.8)`). The generator checks static reachability, not separation from the worker route. These goals do not explain every close pass: most minima are at idle robots, but they create additional route/parking conflicts.

Physical contact is not established or counted. The logs contain only 2D center poses and no contact records/counter. The chassis has MuJoCo contact enabled, but the worker's legs are explicitly non-contact and its collidable torso capsule extends down only to about `z=0.73 m` (the `z=0.88 m` endpoint minus its `0.15 m` radius), while a robot chassis occupies approximately `z=0.035–0.105 m`; those shapes cannot touch. Thus the reported sub-0.1 m values are floor-plane proximity overlaps, not simulated robot-worker body contacts.

The scripted check does not show this pattern: all five scripted logs present (two full auction/nearest runs, one short auction/nearest pair, plus the current full scripted auction log) have a sampled minimum of about `0.900–0.908 m`; the 60-second reference-matching scripted auction log is `0.900 m`. Its fixed route/request geometry did not produce a south-aisle crossing through parked robots in these runs.

**Cause:** the random worker is an open-loop moving obstacle, and robots only avoid its sampled current position while planning. The worker can later walk through a stopped robot, especially along the shared south aisle; help goals are also placed on the worker's route. This is a scenario/control coordination gap, not an allocator-specific failure (both allocators show the same pattern).

**Resolution:** worker-side avoidance was not used because worker movement must remain identical between allocators. The random-only implementation instead moves robots to off-route parking, has them clear the full worker corridor ahead of passage, fixes request stops to seeded durations independent of arrival, and excludes delivery endpoints from the route. See the validation and distance table at the beginning of this file.

## Concept mapping

| Concept | Status | Current implementation |
|---|---|---|
| Activity space `A_h` | Missing | No human-centered polygon or activity-dependent region. |
| Readiness `r_h` | Partial | `perception.py` has rule-based intent labels, including `REQUESTING_HELP`; no fuzzy readiness score or threshold crossing. |
| Approach pose | Partial | Help uses a point one metre left of the worker, not a fuzzy-proxemics distance/side pose. |
| Assignment cost `C(i,h)` | Partial | Auction uses planned route length, path safety, morph cost, and priority. It lacks explicit preemption and activity-space crossing terms; nearest uses straight-line distance. |
| Proxemic budget | Missing | No activity-space occupancy count, soft penalty, or hard reservation. Existing circular human clearance is separate. |
| Baselines | Partial | Nearest mode exists. FCFS and motion-aware allocators are absent; nearest mode is not the complete B0 experiment plug-in. |
| Metrics | Partial | Legacy delivery/help metrics and requested 1.2 m proximity summaries are recorded. Activity-space intrusion and readiness-onset response time are not measured. |

## Document-open items and assumptions

- Still undefined in the documents: exact readiness threshold `θ_r`; initial `k_h` values by activity; yield reroute-versus-pause threshold; camera mounting position; and the LiDAR’s role.
- `X(i,h)` is binary by default; its optional path-length variant is not selected. Sweep ranges for `w1..w3` and `λ` are unspecified.
- The documents do not provide fuzzy membership functions, readiness rule tables, activity-space polygon dimensions, or numerical approach-pose parameters. None were invented here.
- Random-scenario reachability means valid against the static planner map before each run. Dynamic interactions may still leave tasks unfinished within 60 seconds, as shown in the pilot table.
- No social method, threshold, or allocator tuning was performed based on the pilot results.

## Checks and next step

**Checks run:** Python compilation and CLI help; default scripted auction reference match; random static position/route validation for seeds 1–10; 20 headless random runs; per-seed paired scenario-spec and request-time equality checks; initial log poses matched generated starts. The broader repository test suite and viewer mode were not run.

The suggested next step remains defining the activity-space and readiness interfaces and resolving their documented open choices before implementing those mechanisms. Treat this pilot as scenario/allocator plumbing validation only.
