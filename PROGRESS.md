# Simulation Allocator Progress

## Current state: Stage 0 (partial; STOP reached)

The seed-4 nearest failure was delivery-grid deadlock: delivery tasks shared one work-spot row, and robots could occupy one another's targets. A* then returned no path; the controller stopped and retried without recovery. The smallest applied test-bed change staggers work spots between `y=-1.9` and `y=-1.1` for both allocators. It retains four near-aisle spots and uses the same seeded scenario for paired runs. Source change: `smorphi_sim/random_scenario.py`. Backup: `smorphi_sim/backups/pre_stage0_20261213_192531.zip`.

Seed 4 nearest improved from 8 to 40 deliveries and has no active-task no-progress interval over 10 s. Seed 4 auction completed 35 deliveries. The scripted seed-7, 60 s run still matches `reference_metrics.json` exactly: 3 deliveries, 1 help, 7.848 s mean/max wait, 0.900 m minimum distance.

The fix is incomplete. A* replay found no path at the midpoint of the remaining delivery stalls. Active-task no-progress over 10 s remains in 5/10 auction runs (seeds 2, 3, 4, 5, 7) and 3/10 nearest runs (seeds 1, 3, 6). Seed 4 nearest has none. The controller still has no deadlock recovery.

### Paired 180 s random runs

`<0.92 s` is sampled duration in seconds; the parenthesized split is worker standing / walking. Minimums are 2D center distances, not contact measurements.

| Seed | Allocator | Deliveries | Min (m) | Time <0.92 m (s; stand/walk) |
|---:|---|---:|---:|---:|
| 1 | auction | 39 | 0.940 | 0.0 (0.0/0.0) |
| 1 | nearest | 32 | 0.931 | 0.0 (0.0/0.0) |
| 2 | auction | 39 | 0.961 | 0.0 (0.0/0.0) |
| 2 | nearest | 43 | 0.924 | 0.0 (0.0/0.0) |
| 3 | auction | 37 | 0.988 | 0.0 (0.0/0.0) |
| 3 | nearest | 28 | 0.917 | 0.1 (0.1/0.0) |
| 4 | auction | 35 | 0.945 | 0.0 (0.0/0.0) |
| 4 | nearest | 40 | 0.348 | 4.2 (0.0/4.2) |
| 5 | auction | 35 | 0.878 | 0.9 (0.0/0.9) |
| 5 | nearest | 36 | 0.956 | 0.0 (0.0/0.0) |
| 6 | auction | 35 | 0.941 | 0.0 (0.0/0.0) |
| 6 | nearest | 32 | 0.954 | 0.0 (0.0/0.0) |
| 7 | auction | 32 | 0.845 | 1.5 (0.0/1.5) |
| 7 | nearest | 32 | 0.887 | 0.5 (0.5/0.0) |
| 8 | auction | 37 | 0.439 | 3.7 (0.0/3.7) |
| 8 | nearest | 36 | 0.296 | 4.4 (0.0/4.4) |
| 9 | auction | 31 | 0.952 | 0.0 (0.0/0.0) |
| 9 | nearest | 34 | 1.096 | 0.0 (0.0/0.0) |
| 10 | auction | 31 | 0.974 | 0.0 (0.0/0.0) |
| 10 | nearest | 32 | 0.940 | 0.0 (0.0/0.0) |

Below-clearance samples occur while the worker walks for auction seeds 5, 7, 8 and nearest seeds 4, 8; seed 3 nearest and seed 7 nearest occur while standing. The logged minima identify help approaches (auction seed 5 and 8, nearest seed 7), delivery traffic (auction seed 7, nearest seed 4), and an idle robot (nearest seed 8). The worker follows an open-loop route; route replanning is every 0.4 s, and a robot with no path stops. The corridor-yield rule therefore does not guarantee clearance while a robot is blocked or already near the aisle. The two-row change did not eliminate these violations; the worst new minimum is 0.296 m (nearest, seed 8).

**Next:** before Stage 1, add shared no-path recovery and reliable aisle clearing, then rerun Stage 0. Do not start Stage 1 until these test-bed failures are addressed. Older history is in `PROGRESS_ARCHIVE.md` and is superseded where it conflicts with these results.