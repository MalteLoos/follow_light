# Mini Project 2 — The Wall Crossing Challenge (report draft)

> Draft to be ported to the final 2-page report (LaTeX/Word). Numbers come
> from `experiments/results/results.csv` (regenerate table + figures with
> `python3 experiments/analyze.py`). Add group member names.

## 1. Implemented approach

Each e-puck runs an identical, fully decentralized finite-state-machine
controller using only onboard sensing: 8 IR proximity sensors, 8 light
sensors, wheel odometry, and a radio whose emitter range is limited to 1 m.
No global localization or supervisor information is used; a supervisor
process only builds the (randomized) wall, spawns the robots and measures
crossing times.

States: **seek** (phototaxis toward the light on the target side, with
obstacle avoidance), **follow** (wall-following along the dividing wall,
searching for gaps with the lateral IR sensor), **traverse** (passing the
one-robot-wide hole, centering on the gap edges), **clear/park** (freeing
the exit, then stopping near the light). A traverse only counts as a
crossing after purely local validation: corridor evidence from both side
sensors, an increase of measured light intensity during the pass
(direction check), and near-saturation after clearing the exit — an
intensity level geometrically unreachable on the start side. Deadlocks are
resolved with random back-off and a stuck-detection watchdog.

## 2. Swarm-intelligence mechanisms and design iterations

We compared three variants that differ only in how the 1 m radio is used:

- **A — no communication (baseline).** Coordination is purely emergent:
  physical interference at the holes serializes the crossings.
- **B — dispersion + mutual exclusion (final design).** Negative feedback
  only: (i) mutual repulsion spreads robots along the wall so holes are
  searched in parallel; (ii) a robot blocked by another robot U-turns away
  after ~1 s and searches elsewhere, with an inhibition memory
  (response-threshold task reallocation); (iii) an "in-hole" broadcast is
  a local mutex against entering an occupied hole. The swarm distributes
  itself across all k holes although k is unknown to the robots.
- **C — B plus recruitment (positive feedback).** Robots that cross a hole
  broadcast beacons; neighbours within 1 m steer toward the measured
  beacon bearing (ant-pheromone / bee-waggle-dance analogue), and queue at
  the hole with crowd-dependent patience.

All variants satisfy the classic swarm principles — decentralization
(identical controllers, no leader), locality (≤1 m communication, ≤7 cm
sensing), emergence, scalability, robustness to individual failure.

## 3. Simulation setup

Webots R2025a, e-puck robots, 2 m × 3 m arena split by a 3 cm-thick wall
into two 2 m × 1.5 m halves. k ∈ {2, 3, 4} holes of width 10.7 cm
(≈1.5 robot diameters) at random positions; n = 8 robots spawned at random
poses in the left half; a point light (linear attenuation) on the right
side. Mission time = simulated time until the last robot has passed the
wall; timeout 600 s. 5 random seeds per condition (45 runs); the seed
randomizes both spawn poses and hole positions.

## 4. Results

Mean completion time [s] over 5 seeds, n = 8 (see `figures/time_vs_k.png`):

| k | A: baseline | B: dispersion | C: B + recruitment |
|---|---|---|---|
| 2 | 196.8 | 290.5 | 360.8 |
| 3 | 144.4 | 111.8 | 167.5 |
| 4 | 103.4 | 108.8 | 207.7 |

- **All 45/45 runs completed** before timeout — every variant is reliable;
  the mechanisms trade *time*, not *feasibility*.
- **B is the fastest at the recommended settings** (k=3: 23 % faster than
  A, 33 % faster than C) and matches A at k=4.
- **Recruitment (C) is consistently counterproductive**: each hole is a
  one-robot bottleneck, so attracting more robots to a discovered hole
  builds queues while other holes sit idle.
- **Patience vs scarcity trade-off (k=2).** B's quick "U-turn away from a
  blocked hole" back-fires when holes are scarce: with its 1.2 s patience,
  B needs 290 s at k=2 (A: 197 s). Raising the patience to 4 s (about one
  hole service time) repaired k=2 (189 s, now beating A) but regressed
  k=3 from 112 s to 177 s — the optimal waiting threshold depends on the
  hole density, which the robots cannot observe. We kept 1.2 s (best for
  the recommended k ∈ {3,4}); an adaptive threshold learned from locally
  observed service rates is the natural extension.
- More holes → faster missions for A and B (more parallel capacity).

## 5. Insights and lessons learned

- The physical bottleneck makes **congestion, not navigation, the dominant
  cost**. Effective swarm coordination here means *spreading out*, not
  *converging* — negative feedback outperforms positive feedback.
- Emergent queueing through physical interference (A) is already a strong
  coordinator; explicit communication only pays off when it *adds*
  information that interference does not, e.g. "this spot is being served,
  go elsewhere" (B's informed U-turn and in-hole mutex).
- Local light intensity is a surprisingly rich cue: besides navigation it
  provides a robust, purely local "which side am I on" test, because the
  intensity band reachable on the start side is disjoint from the arrival
  band (linear-attenuation light + saturating sensor).
- Wall-corner handling and in-hole deadlocks were the main failure modes;
  randomized back-off and watchdog escapes resolved them without any
  central coordination.
