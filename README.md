# Mini Project 2 — The Wall Crossing Challenge

Swarm of e-puck robots crossing a wall with unknown holes in Webots.
Spec: `Swarm_Robotics_Mini_Project_2 (1).pdf` · Design: `PLAN.md`

## What is Webots? (quick orientation)

Webots is a **free desktop application** (a physics-based robot simulator by
Cyberbotics). It renders the arena in 3D, simulates the robots' motors,
sensors and collisions, and runs each robot's controller program (our Python
scripts) in real time or faster. It is already installed on this machine at
`/Applications/Webots.app` (installed via `brew install --cask webots`).

## Running the simulation (GUI — what you'll demo)

1. Open **Webots** from Applications (or `open -a Webots`).
2. `File > Open World...` → select
   `wall_crossing/worlds/wall_crossing.wbt`.
3. Press the **▶ play button** (top toolbar) to run in real time, or the
   **⏩ fast-forward** button to run as fast as possible.
4. Watch the console at the bottom: the supervisor prints each robot's
   crossing and the final `RESULT ... completion_time=...`.
5. `Ctrl/Cmd-Shift-R` (or the reset button) restarts the run.

The first world load downloads the e-puck/arena asset definitions from the
Webots GitHub (one-time, then cached) — allow it network access.

### Changing the scenario

The world is configured with environment variables (read at world load), so
launch Webots from a terminal to override them:

```bash
WC_N=10 WC_K=2 WC_SEED=7 open -a Webots \
  "wall_crossing/worlds/wall_crossing.wbt"
```

| Variable | Meaning | Default |
|---|---|---|
| `WC_N` | number of robots (spec: 6–10) | 8 |
| `WC_K` | number of holes (spec: 2–4) | 3 |
| `WC_SEED` | random seed (spawns + hole positions) | 1 |
| `WC_ALGO` | `A` = no-comms baseline, `B` = dispersion swarm (default), `C` = B + recruitment | B |
| `WC_TIMEOUT` | mission timeout in simulated seconds | 600 |
| `WC_BATCH` | `1` = quit Webots when the mission ends | 0 |
| `WC_DEBUG` | `1` = per-robot state-change logging | 0 |

## Batch experiments (for the report)

```bash
python3 experiments/run_batch.py --quick     # smoke test (6 runs)
python3 experiments/run_batch.py             # full grid: n×k×{A,B}×10 seeds
```

Results accumulate in `experiments/results/results.csv`
(one row per run: seed, n, k, algorithm, completion time, per-robot times).

## Project layout

```
wall_crossing/worlds/wall_crossing.wbt            arena, light, supervisor
wall_crossing/controllers/epuck_swarm/            robot controller (FSM + swarm)
wall_crossing/controllers/supervisor_arena/       wall builder, spawner, timing
experiments/run_batch.py                          headless experiment grid
```

## How it works (short version — details in PLAN.md)

- Robots use **only local sensing**: 8 IR proximity sensors, 8 light sensors,
  wheel odometry, and a radio limited to **1 m** range (an `Emitter` with
  `range 1.0` mounted in the turret slot). No GPS, no supervisor data.
- Controller FSM: seek light → follow wall → detect gap → traverse →
  clear exit → park near the light.
- **Three algorithm variants** (`WC_ALGO`), forming the evaluation story:
  - **A — baseline, no communication.** Pure emergent coordination through
    phototaxis, wall-following and physical interference.
  - **B — dispersion swarm (default).** The radio is used only for
    *negative feedback*: mutual repulsion spreads robots along the wall,
    a robot blocked by another robot U-turns away after ~1 s and searches
    elsewhere (with an inhibition memory), and an "in-hole" broadcast acts
    as a mutex so nobody piles into an occupied hole. The swarm spreads
    itself across all k holes although k is unknown.
  - **C — B + recruitment (positive feedback).** Robots that cross a hole
    broadcast beacons; neighbours steer toward them (ant-pheromone
    analogue). Measured to be *slower*: attraction re-crowds the
    single-robot bottleneck that dispersion is trying to relieve — a key
    experimental insight for the report.
- The supervisor only builds the arena, spawns robots and measures times —
  it never sends anything to the robots (per the project constraints).
- A traverse only counts as a crossing after purely local validation:
  corridor evidence from both side sensors (with a radio veto against
  robot-made "corridors"), a light-intensity increase during the pass
  (direction check), and near-saturation after clearing the exit (a level
  geometrically unreachable on the start side).

## Verified performance (n = 8, k = 3, 5 seeds each)

| algorithm | mean | range | completed |
|---|---|---|---|
| A: baseline (no comms) | 144 s | 85–192 s | 5/5 |
| **B: dispersion swarm (default)** | **112 s** | **78–151 s** | 5/5 |
| C: B + recruitment | 168 s | 118–220 s | 5/5 |

Every run of every variant completed before timeout. Run-to-run variance
is straggler-dominated; use `experiments/run_batch.py` for statistically
meaningful comparisons across (n, k).
