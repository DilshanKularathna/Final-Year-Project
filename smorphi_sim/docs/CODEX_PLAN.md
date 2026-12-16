# Codex plan: from the current simulation to research results

## Goal
Answer this in simulation: when a worker needs help, does choosing the responder
with activity-space awareness (T1) and limiting crowding (T2) cut response time
and intrusion compared with nearest-robot, and what does it cost in deliveries?

Read `T1-T2-problem-statement.md` (the method) and `../PROGRESS.md` (the state).
Work through the stages in order. Stop only at the points marked STOP.

## Rules
- All methods get the same scenario, request events, approach pose and safety
  clearance (0.92 m). Only responder selection and budget differ.
- Never change the scenario, metrics or values to make the proposed method win.
  Report losses and failures.
- Keep the scripted scenario matching `reference_metrics.json`.
- Allocator, budget and human-model code must not import MuJoCo.
- All values below are PROVISIONAL, not from the literature. Put them in one
  config file.
- Keep PROGRESS.md short: current state, latest results, next step. Move old
  history to PROGRESS_ARCHIVE.md.

## Stage 0: make the test bed sound
1. Find why seed 4 with `nearest` completed only 8 deliveries. Check all runs
   for robots stuck over 10 s.
2. Explain samples below 0.92 m.
3. Fix with the smallest change that applies to all methods. Rerun seeds 1-10.
STOP: report cause, fix and results.

## Stage 1: human model
- Give the worker a true heading and an activity: idle, working, walking.
  Carrying is left out of this version.
- At each request the worker stops, turns towards the aisle and raises a hand.
- Readiness r_h: a simple Mamdani system over orientation, activity, dwell time
  and gesture. Task is created when r_h > 0.6. It is the shared trigger for all
  methods, so this study does not test readiness itself. Say so in PROGRESS.md.
- A_h: one polygon, distances from the worker's centre (front / sides / back):
  working 1.4 / 1.6 / 1.8 m; idle 1.3 all round; walking 2.0 / 1.3 / 1.2 m.
- Measure intrusion (robot-seconds inside true A_h) for every method.

## Stage 2: responder selection (T1)
Add `--allocator proposed`. Score EVERY idle or interruptible robot:
C = w1*T_travel + w2*T_preempt + w3*X, with w1=1, w2=0.5, w3=5 s.
- T_travel: A* path length / robot speed, to the approach pose.
- T_preempt: estimated remaining delivery time in seconds; 0 if idle.
- X: 1 if the path crosses A_h before the final approach, else 0.
- Approach pose: 1.1 m beside the worker, shorter reachable side first.
Keep the old `auction` as a legacy option, not as a result.

## Stage 3: proxemic budget (T2)
Add `--budget none|soft`. For non-responders, when occupancy >= k, add
lambda*(occupancy - k + 1) to the A* cost of entering A_h, in seconds.
k=1 working or walking, k=2 idle, lambda=5 s. If the robot is already inside,
it leaves by the shortest safe path.

Add baseline B2 (`--allocator motion`, none), a simplified version of
motion-pattern (HATA-style) allocation, not a reproduction of the paper:
- Build a map of how often the worker occupies each grid cell from seeds
  201-300, which are used for nothing else.
- T_travel = time along the A* path, with speed multiplied by (1 - 0.5*p),
  where p is the cell's occupancy scaled to 0-1.
- Score every idle or interruptible robot by T_travel + w2*T_preempt.
- No activity, readiness, A_h or budget in its decision.

Add unit tests for stages 1-3. Then run seeds 1-10 for:
B0 (`nearest`, none), B2 (`motion`, none), T1 (`proposed`, none),
T1+T2 (`proposed`, soft).
Report per run and as paired differences: response time (r_h crossing to
arrival), unanswered requests, intrusion, max robots in A_h, deliveries, time
below 0.5 m. Check that the budget actually changes some paths.
STOP: report results and any value that looks wrong.

## Stage 4: final experiments (only after approval)
1. Freeze code and config and record the commit.
2. Seeds 101-200: B0, B2, T1, T1+T2. Report means, 95% confidence intervals and
   paired differences.
3. Busyness: delivery inter-arrival 3, 4.5 and 8 s.
4. Perception error: add noise and delay to what the methods see (not to what
   is measured): position 0, 0.1, 0.3 m; delay 0, 0.2, 0.5 s.
5. Sweep k and lambda on seeds 1-10 only, as a trade-off curve.
Save tables, plots and the commands that reproduce them.

## Not in this plan
Hardware, camera pose detection, VLM, LiDAR and the FCFS baseline.