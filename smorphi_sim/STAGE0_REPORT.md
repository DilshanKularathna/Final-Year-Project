# Stage 0 Verification Report
Generated: 2026-12-14T10:15:20.957136

## Source File Last-Modified Times

| File | Last Modified |
|------|---------------|
| main.py | 2026-12-13T20:05:22.064942 |
| random_scenario.py | 2026-12-13T19:25:40.504499 |
| scheduler.py | 2026-12-12T23:52:23.890665 |
| planner.py | 2026-12-13T20:03:52.657626 |

## Log Files Used (newest per seed/allocator, post-dating sources)

| Seed | Allocator | Log File | Log Modified | Duration |
|------|-----------|----------|--------------|----------|
| 1 | auction | run_random_auction_seed1_20261214T100655_06a10c4a.jsonl | 2026-12-14T10:07:04.006627 | 180s |
| 1 | nearest | run_random_nearest_seed1_20261214T100704_bd2ad273.jsonl | 2026-12-14T10:07:10.107246 | 180s |
| 2 | auction | run_random_auction_seed2_20261214T100710_aec0893b.jsonl | 2026-12-14T10:07:24.099910 | 180s |
| 2 | nearest | run_random_nearest_seed2_20261214T100724_52bd3289.jsonl | 2026-12-14T10:07:34.854781 | 180s |
| 3 | auction | run_random_auction_seed3_20261214T100735_f2eb7aae.jsonl | 2026-12-14T10:07:54.374533 | 180s |
| 3 | nearest | run_random_nearest_seed3_20261214T100755_8b4b5ce4.jsonl | 2026-12-14T10:08:07.839714 | 180s |
| 4 | auction | run_random_auction_seed4_20261214T100808_819bdfbe.jsonl | 2026-12-14T10:08:16.537942 | 180s |
| 4 | nearest | run_random_nearest_seed4_20261214T100817_46674509.jsonl | 2026-12-14T10:08:24.610609 | 180s |
| 5 | auction | run_random_auction_seed5_20261214T100825_91f1daa8.jsonl | 2026-12-14T10:08:39.548706 | 180s |
| 5 | nearest | run_random_nearest_seed5_20261214T100840_2fb86d9f.jsonl | 2026-12-14T10:08:50.655602 | 180s |
| 6 | auction | run_random_auction_seed6_20261214T100851_6861abfe.jsonl | 2026-12-14T10:09:02.977584 | 180s |
| 6 | nearest | run_random_nearest_seed6_20261214T100903_533c309d.jsonl | 2026-12-14T10:09:11.070347 | 180s |
| 7 | auction | run_random_auction_seed7_20261214T100911_a689603d.jsonl | 2026-12-14T10:09:19.092714 | 180s |
| 7 | nearest | run_random_nearest_seed7_20261214T100919_8b897b0e.jsonl | 2026-12-14T10:09:39.119267 | 180s |
| 8 | auction | run_random_auction_seed8_20261214T100939_48476ff1.jsonl | 2026-12-14T10:09:51.293274 | 180s |
| 8 | nearest | run_random_nearest_seed8_20261214T100951_c28bd3a0.jsonl | 2026-12-14T10:10:01.752019 | 180s |
| 9 | auction | run_random_auction_seed9_20261214T101002_d867a677.jsonl | 2026-12-14T10:10:11.985466 | 180s |
| 9 | nearest | run_random_nearest_seed9_20261214T101012_c11e4f2e.jsonl | 2026-12-14T10:10:17.746354 | 180s |
| 10 | auction | run_random_auction_seed10_20261214T101018_35683776.jsonl | 2026-12-14T10:10:28.072733 | 180s |
| 10 | nearest | run_random_nearest_seed10_20261214T101028_23fefc09.jsonl | 2026-12-14T10:10:36.477304 | 180s |

## Per-Run Metrics

| Seed | Alloc | Min Dist (m) | Time <0.5m (s) | Time <0.92m (s) | Stuck Robots | Help Done | Mean Wait (s) | Deliveries | CSV Match |
|------|-------|--------------|----------------|-----------------|--------------|-----------|---------------|------------|-----------|
| 1 | auction | 1.032 | 0.0 | 0.0 | NO | 3 | 5.833 | 31 | YES |
| 1 | nearest | 0.936 | 0.0 | 0.0 | NO | 3 | 4.498 | 22 | YES |
| 2 | auction | 0.944 | 0.0 | 0.0 | NO | 3 | 9.421 | 36 | YES |
| 2 | nearest | 0.977 | 0.0 | 0.0 | NO | 3 | 3.963 | 31 | YES |
| 3 | auction | 0.867 | 0.0 | 1.0 | NO | 3 | 41.373 | 22 | YES |
| 3 | nearest | 0.868 | 0.0 | 1.0 | NO | 3 | 40.537 | 24 | YES |
| 4 | auction | 1.035 | 0.0 | 0.0 | NO | 3 | 11.765 | 33 | YES |
| 4 | nearest | 0.916 | 0.0 | 0.3 | NO | 3 | 4.042 | 35 | YES |
| 5 | auction | 0.871 | 0.0 | 1.3 | NO | 2 | 9.665 | 30 | YES |
| 5 | nearest | 0.961 | 0.0 | 0.0 | NO | 3 | 16.509 | 35 | YES |
| 6 | auction | 0.853 | 0.0 | 1.2 | NO | 3 | 11.379 | 31 | YES |
| 6 | nearest | 0.956 | 0.0 | 0.0 | NO | 3 | 3.865 | 31 | YES |
| 7 | auction | 0.838 | 0.0 | 2.2 | NO | 3 | 10.314 | 20 | YES |
| 7 | nearest | 0.819 | 0.0 | 2.6 | YES | 3 | 13.001 | 19 | YES |
| 8 | auction | 0.937 | 0.0 | 0.0 | NO | 3 | 15.566 | 30 | YES |
| 8 | nearest | 0.949 | 0.0 | 0.0 | NO | 3 | 14.363 | 30 | YES |
| 9 | auction | 0.927 | 0.0 | 0.0 | NO | 3 | 10.077 | 29 | YES |
| 9 | nearest | 0.959 | 0.0 | 0.0 | NO | 3 | 4.629 | 28 | YES |
| 10 | auction | 0.943 | 0.0 | 0.0 | NO | 3 | 4.473 | 29 | YES |
| 10 | nearest | 0.973 | 0.0 | 0.0 | NO | 3 | 3.101 | 29 | YES |

## Totals Per Allocator (seeds 1-10, 30 intervals each)

- **auction**: other_within_1.2m = 14/30 intervals, stuck runs = 0/10, time<0.5m runs = 0/10
- **nearest**: other_within_1.2m = 15/30 intervals, stuck runs = 1/10, time<0.5m runs = 0/10

## Robot Tasks Before First Help Request (Seed 1, Auction)

First help request at t=40.1s. Last control step before: t=40.030s

| Robot | Task ID | Task Kind | Task Stage |
|-------|---------|-----------|------------|
| r1_single | random_delivery_3 | DELIVERY | delivery |
| r2_single | random_delivery_1 | DELIVERY | delivery |
| r3_single | random_delivery_8 | DELIVERY | delivery |

## Stuck Robot Details

### Seed 7 nearest: r3_single on random_delivery_23

- **Stuck window**: t=146.5s for 10.0s (max displacement 0.078m)
- **Stuck position**: [-1.876, -1.071]
- **Task goal**: [-0.4, -1.1]
- **Events during stuck window**:
  - t=146.5s: task_assigned {'record_type': 'task_event', 'event': 'task_assigned', 'time': 146.48399999997133, 'task_id': 'random_delivery_23', 'task_kind': 'DELIVERY', 'robot_id': 'r3_single'}
  - t=146.5s: task_stage_advanced {'record_type': 'task_event', 'event': 'task_stage_advanced', 'time': 146.48399999997133, 'task_id': 'random_delivery_23', 'task_kind': 'DELIVERY', 'robot_id': 'r3_single', 'previous_stage': 'pickup', 'stage': 'delivery'}
  - t=146.6s: no_path {'record_type': 'planner_event', 'time': 146.5839999999718, 'event': 'no_path', 'robot_id': 'r3_single', 'task_id': 'random_delivery_23', 'task_stage': 'delivery', 'start': [-1.9376829814400462, -1.1290306094954077], 'goal': [-0.4, -1.1], 'start_block_reasons': []}
  - t=148.6s: no_path {'record_type': 'planner_event', 'time': 148.58399999998136, 'event': 'no_path', 'robot_id': 'r3_single', 'task_id': 'random_delivery_23', 'task_stage': 'delivery', 'start': [-1.963122020555554, -1.1537396059478797], 'goal': [-0.4, -1.1], 'start_block_reasons': []}
  - t=150.6s: no_path {'record_type': 'planner_event', 'time': 150.5839999999909, 'event': 'no_path', 'robot_id': 'r3_single', 'task_id': 'random_delivery_23', 'task_stage': 'delivery', 'start': [-1.963122020556347, -1.1537396059486569], 'goal': [-0.4, -1.1], 'start_block_reasons': []}
  - t=152.6s: no_path {'record_type': 'planner_event', 'time': 152.58400000000046, 'event': 'no_path', 'robot_id': 'r3_single', 'task_id': 'random_delivery_23', 'task_stage': 'delivery', 'start': [-1.963122020556347, -1.1537396059486569], 'goal': [-0.4, -1.1], 'start_block_reasons': []}
  - t=154.6s: no_path {'record_type': 'planner_event', 'time': 154.58400000001, 'event': 'no_path', 'robot_id': 'r3_single', 'task_id': 'random_delivery_23', 'task_stage': 'delivery', 'start': [-1.963122020556347, -1.1537396059486569], 'goal': [-0.4, -1.1], 'start_block_reasons': []}
  - t=156.6s: no_path {'record_type': 'planner_event', 'time': 156.58400000001956, 'event': 'no_path', 'robot_id': 'r3_single', 'task_id': 'random_delivery_23', 'task_stage': 'delivery', 'start': [-1.963122020556347, -1.1537396059486569], 'goal': [-0.4, -1.1], 'start_block_reasons': []}
- **Distances to goal during stuck window**:
  - r1_single: min=2.252m, max=2.269m, mean=2.253m
  - r2_single: min=0.033m, max=0.104m, mean=0.04m
  - worker: min=1.9m, max=3.869m, mean=2.527m

## Stage 0 Targets Summary

| Seed | Alloc | <0.5m | Stuck>10s | Busy>=2@>50% | Other@1.2m>50% | CSV Match |
|------|-------|-------|-----------|--------------|----------------|-----------|
| 1 | auction | PASS | PASS | PASS | PASS | PASS |
| 1 | nearest | PASS | PASS | PASS | FAIL | PASS |
| 2 | auction | PASS | PASS | PASS | FAIL | PASS |
| 2 | nearest | PASS | PASS | PASS | PASS | PASS |
| 3 | auction | PASS | PASS | PASS | PASS | PASS |
| 3 | nearest | PASS | PASS | PASS | PASS | PASS |
| 4 | auction | PASS | PASS | PASS | FAIL | PASS |
| 4 | nearest | PASS | PASS | PASS | PASS | PASS |
| 5 | auction | PASS | PASS | PASS | FAIL | PASS |
| 5 | nearest | PASS | PASS | PASS | FAIL | PASS |
| 6 | auction | PASS | PASS | PASS | PASS | PASS |
| 6 | nearest | PASS | PASS | PASS | FAIL | PASS |
| 7 | auction | PASS | PASS | PASS | FAIL | PASS |
| 7 | nearest | PASS | FAIL | PASS | FAIL | PASS |
| 8 | auction | PASS | PASS | PASS | FAIL | PASS |
| 8 | nearest | PASS | PASS | PASS | FAIL | PASS |
| 9 | auction | PASS | PASS | PASS | PASS | PASS |
| 9 | nearest | PASS | PASS | PASS | FAIL | PASS |
| 10 | auction | PASS | PASS | PASS | FAIL | PASS |
| 10 | nearest | PASS | PASS | PASS | PASS | PASS |

**OVERALL: SOME FAIL**