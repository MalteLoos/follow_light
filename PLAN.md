# Mini Project 2 — The Wall Crossing Challenge: Project Plan

Source: `Swarm_Robotics_Mini_Project_2 (1).pdf`. Everything below is derived from and constrained by that spec.

---

## 1. Requirements extracted from the PDF (must match exactly)

### Scenario
- Closed arena, **2 m × 3 m**, divided by an obstacle wall into two halves of **2 m × 1.5 m** each.
- **n robots** (e-pucks) spawned at **random positions in the left half**.
- The wall has **k holes**; k is **fixed per simulation but unknown to the robots**.
- Hole width ≈ **1.5 × robot diameter**. E-puck diameter = 71 mm → hole width ≈ **106–107 mm**. Only one robot fits through at a time (physical bottleneck).
- A **light source on the right side**; robots may use light sensors for navigation and for detecting arrival on the target side.
- **Mission complete** when the **last** robot has crossed to the right side.
- **Performance objective: minimize total mission completion time.**

### Hard constraints (Section 4.1)
1. Robot controller must **not** use external localization, global position info, or the Webots supervisor view.
2. Controller relies **only on the robot's own sensing and local interaction**.
3. Robot-to-robot communication, if used, limited to **≤ 1 m range**.
4. **At least one explicit swarm-intelligence mechanism** must be implemented.

### Recommended default environment (Section 4.2)
- Robots: **6 ≤ n ≤ 10**
- Holes: **2 ≤ k ≤ 4**

### Platform (Section 3)
- Default: **Webots + e-puck**. Alternatives need lecturer approval → we use Webots (no approval risk).

### Deliverables & grading (Section 5)
- Fully functional simulation (**50%**).
- Report, **max 2 pages**: approach, swarm-intelligence mechanism, simulation setup, results, insights/lessons (**25% algorithm quality + 25% evaluation & results**).
- Group of 2–3 students. Optional leaderboard bonus up to +20% (criteria announced later — design for low completion time to be ready for it).

---

## 2. Webots world design (exact settings)

### Arena
- `RectangleArena` with `floorSize 3 2` (x = 3 m long axis, y = 2 m), `wallHeight 0.1`.
- Coordinate convention: wall at **x = 0**; left half x ∈ [−1.5, 0), right half x ∈ (0, 1.5].

### Dividing wall
- Built from static box `Solid` nodes (e.g. `Wall` or `WoodenBox`-style geometry), thickness ~0.02–0.05 m, height 0.1 m (well above the e-puck's IR sensor height, so IR sees it reliably).
- Wall spans the full 2 m width and **touches both side walls** — the only openings are the k holes.
- Each hole: **0.107 m** gap. Hole positions parameterizable; segment lengths computed from hole positions.
- k configurable **2–4**; default demo value **k = 3**.

### Light source
- `PointLight` (or `SpotLight`) at the right end, e.g. position (1.35, 0, 0.15), `castShadows FALSE`, intensity/attenuation tuned so the e-puck light sensors read a usable gradient from anywhere in the arena (verify: readings must differ measurably between left half, wall, and right half). Note: Webots e-puck light sensors return **lower values for more light**.

### Robots
- Standard `E-puck` PROTO, **n = 6…10** (default demo **n = 8**), random poses in left half (x ∈ [−1.4, −0.1], y ∈ [−0.9, 0.9], random heading), minimum spacing so they don't spawn overlapping.
- In each e-puck `turretSlot`: add **`Emitter` + `Receiver`** (radio, `range 1.0`, same channel) → satisfies the ≤ 1 m communication constraint by construction. The Webots `Receiver` gives **signal strength and relative emitter direction**, which counts as local sensing (like an IR/sound beacon) — no global positions ever exchanged.
- Sensors used: 8 IR proximity sensors (`ps0–ps7`), 8 light sensors (`ls0–ls7`), wheel encoders. No GPS, no compass, no supervisor data in the controller.

### Supervisor (metrics & setup only — legal use)
- One `Robot { supervisor TRUE }` node running a separate controller that:
  1. Randomizes robot spawn poses (and optionally hole layout) at reset, from a seed.
  2. Watches robot x-positions to timestamp each crossing and detect mission completion (last robot x > wall + margin).
  3. Logs `seed, n, k, per-robot crossing times, total completion time` to CSV and stops/reloads the run.
- This is environment setup + measurement. **No information flows from supervisor to robot controllers**, so constraint 4.1 is respected.

### Simulation settings
- `WorldInfo.basicTimeStep 32` (e-puck default; controller step 64 ms is fine), default physics. Completion time measured in **simulated seconds**, so controller language doesn't affect the score.

---

## 3. Robot controller architecture (common to all options)

Finite state machine (FSM) per robot — itself a clean, defensible design for the report:

| State | Behavior | Transition out |
|---|---|---|
| `SEEK_LIGHT` | Phototaxis: steer toward stronger light (differential of left/right light sensors) + inter-robot collision avoidance (Braitenberg on IR) | Front IR detects wall → `WALL_FOLLOW` |
| `WALL_FOLLOW` | Follow the wall keeping it on one side (side IR distance control); direction chosen per the swarm option below | Side IR loses wall + light ahead → `TRAVERSE`; timeout/congestion → reverse direction |
| `TRAVERSE` | Enter the gap; center in the hole by balancing left/right front IR; slow speed | Light level jumps above "right side" threshold and wall behind → `CLEAR_EXIT` |
| `CLEAR_EXIT` | Drive forward/away from the hole a fixed distance so the exit stays free | → `DONE` |
| `DONE` | Park (small dispersion so finished robots never block traffic) | — |

Cross-cutting behaviors:
- **Hole contention resolution:** if a robot inside/entering a hole detects another robot head-on (IR pattern + optional "I'm in the hole" ping), it backs off for a random time (exponential backoff, like CSMA) — prevents deadlock in the one-robot-wide gap.
- **Arrival detection is purely local:** calibrated light-sensor threshold (right side is much brighter), no position used.

---

## 4. Swarm-intelligence mechanism — OPTIONS

The 25% "algorithm quality" grade rewards explicit swarm principles: decentralization, local interaction, positive/negative feedback, emergence, robustness/scalability. Three candidate designs, in increasing sophistication:

### Option A — Emergent baseline (no communication)
Phototaxis + wall-following with **randomized follow direction** + density-based repulsion (robots avoid crowded wall segments using IR readings of neighbors).
- Swarm principle: emergence from simple local rules; implicit coordination through physical interference (robots "queue" naturally).
- ✅ Simplest, very robust, always works. ✅ Serves as the **experimental baseline** in the report.
- ❌ Weakest claim to an "explicit" swarm mechanism; holes far from a robot's search direction are found slowly.

### Option B — Hole recruitment with congestion control (RECOMMENDED)
Bee/ant-inspired **recruitment + threshold-based task reallocation** over the 1 m radio:
- A robot that finds/passes a hole broadcasts a short **"hole here" beacon** while near it (and, after crossing, briefly from the other side). Neighbors within 1 m read **signal direction + strength** and bias their wall-following toward the beacon → **positive feedback** (recruitment, like ant pheromone trails / bee waggle dance).
- Each waiting robot estimates **local queue density** (count of distinct beacon/ping IDs heard per second + front IR blocked time). Above a threshold, it abandons that hole and wall-follows away to search for another → **negative feedback** (congestion control, response-threshold task allocation).
- The balance of the two feedbacks makes the swarm **automatically distribute itself across all k holes without knowing k** — exactly the exam question the spec is asking.
- ✅ Textbook swarm intelligence, easy to name mechanisms in the report; measurably faster than Option A when k ≥ 2. ✅ Fully local, ≤ 1 m, decentralized.
- ❌ More tuning (beacon rates, thresholds, backoff).

### Option C — Gossip "virtual pheromone" relay
Like B, but hole announcements are **relayed hop-by-hop** with a decaying strength value (a pheromone field living on the robot network instead of the environment). Robots climb the gradient of the strongest received value.
- ✅ Most impressive; propagates hole knowledge beyond 1 m; closest to ACO stigmergy.
- ❌ Hardest to tune (evaporation/decay rates, message storms, stale trails); risk of over-recruitment to one hole unless combined with B's congestion control anyway. More failure modes before the deadline.

**Recommendation: implement A first (it's ~80% of the code and the report baseline), then add B on top. Treat C as a stretch goal for the leaderboard only if A+B are done and stable.**

---

## 5. Repository / file layout

```
Group Project 2/
├── PLAN.md                          ← this file
├── wall_crossing/                   ← Webots project dir
│   ├── worlds/
│   │   └── wall_crossing.wbt        ← arena, wall(k holes), light, n e-pucks, supervisor
│   └── controllers/
│       ├── epuck_swarm/
│       │   └── epuck_swarm.py       ← FSM + swarm mechanism (flag to toggle A vs B)
│       └── supervisor_metrics/
│           └── supervisor_metrics.py ← spawn randomization, timing, CSV logging, auto-reset
├── experiments/
│   ├── run_batch.py                 ← launches `webots --batch --mode=fast` over seeds × (n,k)
│   ├── results/                     ← CSVs
│   └── analysis.ipynb               ← stats + plots for the report
└── report/
    └── report (LaTeX or Word, 2 pages max)
```

Controller language: **Python** (fast iteration; score is simulated time, so Python's wall-clock overhead doesn't hurt the grade — only batch-run duration, mitigated by `--mode=fast`).

---

## 6. Evaluation plan (drives the 25% "Evaluation and results" grade)

- **Metric:** total mission completion time (simulated s); secondary: per-robot crossing times (median, spread), throughput per hole.
- **Factors:** n ∈ {6, 8, 10} × k ∈ {2, 3, 4} × algorithm ∈ {A baseline, B swarm} — 18 cells.
- **Repetitions:** ≥ 10 random seeds per cell (randomized spawns; hole positions fixed or randomized — report which).
- **Timeout:** cap runs (e.g. 10 simulated minutes) and record failures, if any.
- **Analysis:** mean ± std bar/box plots of completion time per (n, k); A vs B comparison showing the swarm mechanism's benefit; scalability comment (time vs n).
- **Insights section material:** congestion at holes as the bottleneck, recruitment vs crowding trade-off, robustness to k unknown.

---

## 7. Report skeleton (2 pages)

1. **Approach** (¼ page): FSM + phototaxis + wall-following, arena/constraints compliance.
2. **Swarm-intelligence mechanism** (½ page): recruitment (positive feedback) + congestion-threshold reallocation (negative feedback); map to swarm principles: decentralization, locality, emergence, scalability, robustness.
3. **Simulation setup** (¼ page): arena dims, hole width 1.5×∅, n/k ranges, 1 m radio, no global localization, seeds.
4. **Results** (¾ page): plots + table, A vs B.
5. **Insights & lessons** (¼ page).

---

## 8. Milestones

| # | Milestone | Definition of done |
|---|---|---|
| 1 | World building | `wall_crossing.wbt` opens; wall + 3 holes + light + 8 e-pucks; supervisor randomizes spawns |
| 2 | Baseline controller (Option A) | All robots reliably cross for n=8, k=3 within timeout; no hole deadlocks over 10 seeds |
| 3 | Swarm mechanism (Option B) | Recruitment + congestion control working; B beats A on average completion time |
| 4 | Batch experiments | 18 cells × 10 seeds CSVs collected; notebook with plots |
| 5 | Report + polish | 2-page report done; README with run instructions; (optional) Option C for leaderboard |

---

## 9. Risks & mitigations

| Risk | Mitigation |
|---|---|
| Two robots meet head-on inside a hole → deadlock | Random exponential backoff + reverse; "in-hole" ping suppresses entry attempts |
| Finished robots block hole exits from the right side | `CLEAR_EXIT` state: drive ≥ 20 cm past the wall before parking, park near arena edges |
| Light gradient too flat / saturated for navigation | Tune light intensity + attenuation early (milestone 1); fallback: use light only for arrival detection and keep wall-following for search |
| Hole false-positives at wall/arena-wall junctions | Wall built flush to arena sides; hole check requires both "side IR gap" and "light ahead brighter" |
| Recruitment over-crowds one hole | Congestion threshold (negative feedback) — core of Option B |
| Batch runs too slow in Python | `webots --batch --mode=fast --no-rendering` |
