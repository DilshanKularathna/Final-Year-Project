# docs/EXPERIMENT_LOG.md — Structured Thesis Benchmarks

**Purpose:** Structured table for thesis benchmark results. Each run logged with Run ID, Algorithm/Params, and evaluation metrics. Unrun experiments marked `[PENDING EXPERIMENT]`.

**Rules:**
- Never fabricate benchmark numbers or experimental results.
- Mark unrun experiments clearly as `[PENDING EXPERIMENT]`.
- Report actual results only; do not extrapolate.

---

## Run Log

| Run ID | Algorithm/Params | Min Human Clearance (m) | Collisions | Task Completion Time (s) | Notes |
|--------|------------------|-------------------------|------------|--------------------------|-------|
| scripted-seed7-auction | auction, scripted, 60 s | 0.900 | 0 | — | Matches reference_metrics.json exactly: 3 deliveries, 1 help, 7.848 s mean/max wait |
| random-seed1-auction | auction, random, 180 s | — | — | — | [PENDING EXPERIMENT] |
| random-seed1-nearest | nearest, random, 180 s | — | — | — | [PENDING EXPERIMENT] |
| random-seed2-auction | auction, random, 180 s | — | — | — | [PENDING EXPERIMENT] |
| random-seed2-nearest | nearest, random, 180 s | — | — | — | [PENDING EXPERIMENT] |
| random-seed3-auction | auction, random, 180 s | — | — | — | [PENDING EXPERIMENT] |
| random-seed3-nearest | nearest, random, 180 s | — | — | — | [PENDING EXPERIMENT] |
| random-seed4-auction | auction, random, 180 s | — | — | — | [PENDING EXPERIMENT] |
| random-seed4-nearest | nearest, random, 180 s | — | — | — | [PENDING EXPERIMENT] |
| random-seed5-auction | auction, random, 180 s | — | — | — | [PENDING EXPERIMENT] |
| random-seed5-nearest | nearest, random, 180 s | — | — | — | [PENDING EXPERIMENT] |
| random-seed6-auction | auction, random, 180 s | — | — | — | [PENDING EXPERIMENT] |
| random-seed6-nearest | nearest, random, 180 s | — | — | — | [PENDING EXPERIMENT] |
| random-seed7-auction | auction, random, 180 s | — | — | — | [PENDING EXPERIMENT] |
| random-seed7-nearest | nearest, random, 180 s | — | — | — | [PENDING EXPERIMENT] — Known stuck robot issue (r3_single on random_delivery_23) |
| random-seed8-auction | auction, random, 180 s | — | — | — | [PENDING EXPERIMENT] |
| random-seed8-nearest | nearest, random, 180 s | — | — | — | [PENDING EXPERIMENT] |
| random-seed9-auction | auction, random, 180 s | — | — | — | [PENDING EXPERIMENT] |
| random-seed9-nearest | nearest, random, 180 s | — | — | — | [PENDING EXPERIMENT] |
| random-seed10-auction | auction, random, 180 s | — | — | — | [PENDING EXPERIMENT] |
| random-seed10-nearest | nearest, random, 180 s | — | — | — | [PENDING EXPERIMENT] |

---

## Evaluation Metrics Definitions

| Metric | Definition |
|--------|------------|
| Minimum Human Clearance | Min 2D center distance robot–human over run (meters) |
| Collisions | Count of contacts below safety threshold per run |
| Task Completion Time | Time from task creation to completion (seconds) |
| Path Smoothness | Integrated curvature along executed path |
| Compute Latency | Per-control-step execution time (milliseconds) |

---

## Ablation Study Structure

Planned ablation variables (not yet run):
- With/without keepout mask
- With/without proxemic budget
- With/without aisle-clearing recovery
- Auction vs nearest allocator

All ablation runs must use identical seeds and task stream for comparability.
