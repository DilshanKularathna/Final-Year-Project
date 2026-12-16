# T1+T2 Frozen Problem Statement
## Activity-Space-Aware Responder Selection and Proxemic Budgeting for Multi-Robot Fleets

Status: frozen working definition — supersedes the "method sketch" level of detail in the gap-analysis doc. Changes to this document should be deliberate, not incidental drift while coding. Implementation design: see `system-architecture.md`.

---

## 1. Research question (final wording)

> Can a fleet of mobile robots that shares a camera-built model of each human's activity space and interaction readiness (i) select a responder and an approach pose per implicit human request, and (ii) enforce a capacity-limited budget on how many robots may simultaneously occupy that human's activity space — so as to reduce response time and cumulative intrusion relative to distance-based and human-motion-aware (non-social) baselines, without a significant loss of fleet throughput?

Two sub-claims, kept explicitly separate because they're evaluated differently:
- **T1 (responder selection):** faster, better-targeted response than baselines that ignore activity space / readiness.
- **T2 (proxemic budget):** lower cumulative intrusion than baselines that only apply a per-robot circular buffer, at an acceptable throughput cost.

---

## 2. Definitions (fixed notation)

- **Human state** for person *h* at time *t*: position, velocity, body orientation, activity label ∈ {idle, working-at-rack, walking, carrying}, dwell time at current location.
- **Activity space** `A_h(t)`: a polygon around *h*, sized/shaped by activity label (Sirithunge-style region, simplified to one polygon rather than multiple concentric levels for this project — see §4 scope).
- **Readiness score** `r_h(t) ∈ [0,1]`: output of a Mamdani fuzzy system. Inputs: orientation toward nearest robot/aisle, activity label, dwell time, explicit gesture (hand-raise/beckon). This is a **static, hand-tuned fuzzy system**, not an online-adapted one (see §4).
- **Service task** `τ_h`: created when `r_h(t)` crosses threshold `θ_r`. Priority `p_h = r_h(t)` at creation time (simplest monotonic mapping; revisit only if trivial version underperforms).
- **Occupancy** `occ_h(t)`: count of robots whose footprint currently intersects `A_h(t)`.
- **Budget** `k_h(activity)`: capacity limit for simultaneous occupancy, e.g. `k = 1` when working, `k = 2` when idle (placeholder values — tune in simulation sweep, §3.2).

---

## 3. The two mechanisms, precisely

### 3.1 Responder selection (T1)

For each open service task `τ_h` and each candidate robot `i`, define assignment cost:

```
C(i, h) = w1 · T_travel(i, approach_pose(h))
        + w2 · T_preempt(i)
        + w3 · X(i, h)
```

- `T_travel`: time for robot *i* to reach the proxemically-valid approach pose for *h* (pose chosen by the fuzzy-proxemics distance/side model, carried over from Samarakoon's single-robot work).
- `T_preempt`: cost of interrupting robot *i*'s current task (0 if idle; otherwise proportional to remaining task time / re-routing cost).
- `X(i, h)`: **prospective** activity-space crossing cost for robot *i*'s own path to the approach pose — binary (crosses / doesn't) as the default, with path-length-inside-`A_h` as a stretch variant if time permits.
- `w1, w2, w3`: weights, swept during the simulation parameter study, not hand-fixed.

Assignment solved per re-plan cycle (1–2 Hz) via Hungarian algorithm / simple auction over the open task pool.

**Important boundary (resolves the circularity risk flagged earlier):** `X(i, h)` in the cost function only prices the *responder's own, necessary* entry into `A_h` — it is a dispatch heuristic, not the reported outcome. The evaluation metric for intrusion (§5) is the **realized, time-integrated occupancy of `A_h` by the whole fleet**, responder included. That metric is shaped by the assignment cost *and* by the budget mechanism's effect on non-responders (§3.2) *and* by how well non-responders yield — so comparing it against baselines that have no such term at all (B0, B1, B2) is a genuine test of the mechanism, not a tautology.

### 3.2 Proxemic budget (T2) — resolved as soft, not hard

Decision: **soft (penalty-based) by default**, not a hard reservation/mutex.

Reasoning: a hard cap refuses entry once `occ_h = k_h`, which is clean to implement and reason about, but risks deadlock/starvation under real demand (S2 "concurrent requests" and S3 "crowding" scenarios are explicitly designed to stress this). A soft budget stays feasible under load and gives a tunable parameter — which is also what the plan already commits to sweeping in simulation. Formally, for a robot *i* considering entering `A_h`:

```
cost_budget(h) = 0                                  if occ_h(t) < k_h
cost_budget(h) = λ · (occ_h(t) − k_h + 1)            otherwise
```

`λ` swept in simulation alongside `k_h`. A **hard-reservation variant is kept as a simulation-only ablation** (cheap to test at scale, never used on hardware, where feasibility under real timing matters more than purity of the constraint).

Non-responder behavior under budget pressure: re-route around `A_h` if a path exists without material detour cost; otherwise pause at the boundary. (Exact re-route-vs-pause threshold — a minor tuning parameter, not a design decision — set during implementation.)

---

## 4. Explicit scope boundary: what we are deliberately NOT doing

State these up front so a panel familiar with the source literature doesn't read them as oversights:

1. **Readiness is static, not adaptive.** Samarakoon/Muthugala's UMUAI 2023 fuzzy proxemics *learns* per-user interpersonal distance from feedback over time. We use a hand-tuned, non-adaptive fuzzy system. Justification: online per-user adaptation needs repeated interaction with the *same* identified person across sessions, which is out of scope for a 12-week multi-robot study where the novelty is the fleet mechanism, not the single-human model. Flagged as future work.
2. **Activity space is one polygon, not multi-level regions.** Sirithunge's model has graded levels (e.g. near/far activity space). We use a single polygon sized per activity label. Simplification for tractable real-time computation across the fleet; multi-level is a stretch goal only if time allows.
3. **No cross-session human re-identification.** Each trial treats detected humans as fresh; no persistent identity/profile across trials.
4. **Robot localization and mapping are infrastructure-provided, not onboard.** Robot poses come from fiducial (ArUco) markers seen by the same overhead camera that builds the human model; the arena map is a measured static layout, not built by SLAM. This is a testbed stand-in for the onboard localization (e.g. LiDAR SLAM) that commercial AMRs report to their fleet managers. The robots still behave as AMRs, not AGVs: they plan their own paths, re-route, yield and receive tasks dynamically. The coordination method consumes only robot poses (through the `WorldAdapter` interface) and is independent of how they are obtained. No contribution is claimed in navigation or localization. Suggested thesis wording: *"Robot poses are obtained from fiducial markers observed by the infrastructure camera, standing in for the onboard localization (e.g. LiDAR SLAM) that commercial AMRs report to their fleet managers. The proposed coordination method consumes only robot poses and is independent of how they are obtained."*

---

## 5. Evaluation split (what gets measured where, and why it isn't circular)

| Quantity | Used as... | Computed from |
|---|---|---|
| `X(i,h)` crossing cost | **input** to dispatch decision | prospective, responder-only, per assignment |
| `cost_budget(h)` | **input** to dispatch/yield decision | prospective, per candidate robot |
| Time-integrated activity-space intrusion (robot-seconds inside `A_h`, all robots) | **reported outcome metric** | realized trajectories, post-hoc, whole fleet |
| Max simultaneous robots within 1.2 m of a human | **reported outcome metric** | realized trajectories |
| Response time (readiness onset → robot at approach pose) | **reported outcome metric** | realized |
| Camera localization error | **reported perception metric** | camera vs a tape-measured floor grid (robots and people placed at known points). The 2D LiDAR is not used for full-arena ground truth: its single scan plane either passes over the ~10–15 cm robots or is blocked by the racks. Optional: LiDAR mounted low at one aisle end for in-motion checks in that aisle only. |

Baselines (B0 nearest-robot/circular proxemics, B1 FCFS, B2 HATA-style motion-pattern-only) have none of the §3 mechanisms, so comparing realized intrusion and response time against them is a fair test of whether the mechanism does what it's designed to do — not a measurement of the design cost itself.

---

## 6. Human-subject scope — revised (no ethics dependency)

Per team decision 2026-11-27: the 3-person project team serves as the validators/pilots for scenarios S1–S5, replacing the originally planned 12–20-participant external study. Consequences:
- No ethics application needed; removes that critical-path item from the plan entirely.
- **Objective metrics (response time, throughput, intrusion, near-misses) are the primary reported outcomes.**
- Subjective measures (Godspeed, RoSAS, legibility item) are collected from the n=3 team as **informal, non-generalizable internal pilot data** — reported as such, not as a powered human-factors result.
- Simulation study (scaling to more robots/humans, parameter sweeps of `w1..w3`, `k_h`, `λ`) becomes relatively more important as the source of statistically meaningful results, since the hardware trial has only 2–4 robots and no powered human sample.

---

## 7. Open items still to pin down (not blocking, but tracked)

- Exact values for `θ_r` (readiness threshold) and initial `k_h` by activity — start with placeholders above, tune against annotated video.
- Re-route-vs-pause threshold for yielding robots.
- Whether `X(i,h)` is binary or path-length-weighted — default binary, revisit only if dispatch quality is poor in early tests.
- Phone camera mounting position (high corner, oblique view preferred) — decide when the arena is built.
- Role of the LiDAR (aisle-end in-motion check, one-time mapping, or unused).

---

## 8. Confirmatory search note (2026-11-27)

Ran a second-pass web/arXiv check specifically targeting the T1 gap claim (beyond what the original gap-analysis doc covered). No paper found formulates fleet-level responder selection or proxemic budgeting driven by activity-space/readiness. Closest adjacent items, both consistent with the original doc's categorization:
- arXiv:2508.19731 (IROS 2025), "Efficient Human-Aware Task Allocation for Multi-Robot Systems in Shared Environments" — human-aware task allocation using historical pedestrian-motion models (Maps of Dynamics), not activity space/readiness. Confirms rather than threatens the gap; cite as a current HATA-style comparator.
- arXiv:2507.10960, "Whom to Respond To? A Transformer-Based Model for Multi-Party Social Robot Interaction" — inverse axis: one robot choosing which of several *humans* to respond to, not a fleet choosing which *robot* responds. Useful as a "near-miss, wrong direction" contrast in the lit review.

A full IEEE Xplore/Scopus search will not be run (no institutional library access, 2026-11-30); this is recorded as a stated limitation in `literature-review.md`. The closest prior system found later (Talebpour, EPFL 2018) is covered in `lit-review-pass2-findings.md`.
