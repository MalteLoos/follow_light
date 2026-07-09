"""Arena supervisor for the Wall Crossing Challenge.

Responsibilities (environment setup + measurement ONLY -- no information is
ever sent to the robot controllers, per the project constraints):
  1. Build the dividing wall at x = 0 with k holes at random positions.
  2. Spawn n e-pucks at random poses in the left half of the arena.
  3. Timestamp each robot's wall crossing and the mission completion time.
  4. Append one CSV row per run and (in batch mode) quit the simulation.

Configuration via environment variables:
  WC_N       number of robots            (default 8,  spec: 6..10)
  WC_K       number of holes             (default 3,  spec: 2..4)
  WC_SEED    RNG seed for spawns/holes   (default 1)
  WC_ALGO    forwarded to robots: A=no-comms baseline, B=swarm (default B)
  WC_TIMEOUT mission timeout, sim sec    (default 600)
  WC_BATCH   1 = quit Webots when done   (default 0)
  WC_LOG     CSV output path             (default <project>/results/results.csv)
"""

import os
import random
import sys
from datetime import datetime

from controller import Supervisor

# ---------------------------------------------------------------- constants
ARENA_X = 3.0           # arena length  (x, crossing direction)
ARENA_Y = 2.0           # arena width   (y)
WALL_THICKNESS = 0.03
WALL_HEIGHT = 0.1
EPUCK_DIAMETER = 0.071
HOLE_WIDTH = round(1.5 * EPUCK_DIAMETER, 4)   # 0.1065 m, per spec
HOLE_SIDE_MARGIN = 0.20     # min distance hole centre <-> arena side wall
HOLE_MIN_SEPARATION = 0.35  # min distance between hole centres
CROSSED_X = 0.08            # robot centre past this x counts as crossed

N = int(os.environ.get("WC_N", "8"))
K = int(os.environ.get("WC_K", "3"))
SEED = int(os.environ.get("WC_SEED", "1"))
ALGO = os.environ.get("WC_ALGO", "B")
TIMEOUT = float(os.environ.get("WC_TIMEOUT", "600"))
BATCH = os.environ.get("WC_BATCH", "0") == "1"
LOG_PATH = os.environ.get(
    "WC_LOG",
    os.path.join(os.path.dirname(__file__), "..", "..", "results", "results.csv"),
)

rng = random.Random(SEED)
sup = Supervisor()
timestep = int(sup.getBasicTimeStep())
root_children = sup.getRoot().getField("children")


def log(msg):
    print(f"[supervisor] {msg}", flush=True)


# ------------------------------------------------------------- wall builder
def place_holes():
    """Random hole centre y-positions with margins and minimum separation."""
    lo = -ARENA_Y / 2 + HOLE_SIDE_MARGIN
    hi = ARENA_Y / 2 - HOLE_SIDE_MARGIN
    for _ in range(10000):
        centres = sorted(rng.uniform(lo, hi) for _ in range(K))
        if all(b - a >= HOLE_MIN_SEPARATION for a, b in zip(centres, centres[1:])):
            return centres
    sys.exit("could not place holes -- relax margins")


def build_wall(hole_centres):
    """Create static wall segments covering y in [-1,1] except the holes."""
    edges = [-ARENA_Y / 2]
    for c in hole_centres:
        edges += [c - HOLE_WIDTH / 2, c + HOLE_WIDTH / 2]
    edges.append(ARENA_Y / 2)
    for i in range(0, len(edges), 2):
        y0, y1 = edges[i], edges[i + 1]
        length = y1 - y0
        if length <= 0.001:
            continue
        cy = (y0 + y1) / 2
        node = f"""
        Solid {{
          translation 0 {cy:.4f} {WALL_HEIGHT / 2}
          name "wall_seg_{i // 2}"
          children [
            Shape {{
              appearance PBRAppearance {{
                baseColor 0.45 0.3 0.18
                roughness 1
                metalness 0
              }}
              geometry Box {{ size {WALL_THICKNESS} {length:.4f} {WALL_HEIGHT} }}
            }}
          ]
          boundingObject Box {{ size {WALL_THICKNESS} {length:.4f} {WALL_HEIGHT} }}
        }}"""
        root_children.importMFNodeFromString(-1, node)


# ------------------------------------------------------------ robot spawner
def spawn_robots():
    """Random non-overlapping poses in the left half; returns robot nodes."""
    poses = []
    while len(poses) < N:
        x = rng.uniform(-1.35, -0.20)
        y = rng.uniform(-0.85, 0.85)
        if all((x - px) ** 2 + (y - py) ** 2 > 0.15 ** 2 for px, py, _ in poses):
            poses.append((x, y, rng.uniform(-3.14159, 3.14159)))
    nodes = []
    for i, (x, y, a) in enumerate(poses):
        node = f"""
        DEF EP{i} E-puck {{
          translation {x:.4f} {y:.4f} 0
          rotation 0 0 1 {a:.4f}
          name "e{i}"
          controller "epuck_swarm"
          turretSlot [
            Emitter {{ name "rtx" range 1.0 }}
            Receiver {{ name "rrx" }}
          ]
        }}"""
        root_children.importMFNodeFromString(-1, node)
        nodes.append(sup.getFromDef(f"EP{i}"))
    return nodes


# ------------------------------------------------------------------ logging
def write_csv(status, total_time, cross_times):
    os.makedirs(os.path.dirname(os.path.abspath(LOG_PATH)), exist_ok=True)
    new = not os.path.exists(LOG_PATH)
    with open(LOG_PATH, "a") as f:
        if new:
            f.write("timestamp,seed,n,k,algo,status,completion_time,"
                    "crossing_times\n")
        times = ";".join(f"{t:.2f}" if t is not None else "NA"
                         for t in cross_times)
        f.write(f"{datetime.now().isoformat(timespec='seconds')},{SEED},{N},"
                f"{K},{ALGO},{status},{total_time:.2f},{times}\n")


def finish(status, total_time, cross_times):
    write_csv(status, total_time, cross_times)
    log(f"RESULT status={status} completion_time={total_time:.2f}s "
        f"(seed={SEED} n={N} k={K} algo={ALGO})")
    if BATCH:
        sup.simulationQuit(0 if status == "ok" else 1)
    else:
        sup.setLabel(0, f"MISSION {status.upper()} - t = {total_time:.1f} s",
                     0.05, 0.05, 0.09, 0x00FF00, 0)
        sup.simulationSetMode(Supervisor.SIMULATION_MODE_PAUSE)


# --------------------------------------------------------------------- main
holes = place_holes()
build_wall(holes)
robots = spawn_robots()
log(f"seed={SEED} n={N} k={K} algo={ALGO} "
    f"holes_y={[round(h, 3) for h in holes]}")

cross_time = [None] * N
while sup.step(timestep) != -1:
    t = sup.getTime()
    for i, node in enumerate(robots):
        if cross_time[i] is None and node.getPosition()[0] > CROSSED_X:
            cross_time[i] = t
            done = sum(x is not None for x in cross_time)
            log(f"t={t:7.2f}s  robot e{i} crossed ({done}/{N})")
    if all(x is not None for x in cross_time):
        finish("ok", t, cross_time)
        break
    if t > TIMEOUT:
        finish("timeout", t, cross_time)
        break
