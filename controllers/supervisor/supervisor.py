import math
import random
from controller import Supervisor

# --- configuration -----------------------------------------------------------
NUM_ROBOTS = 10
NUM_HOLES = 3

ROBOT_DEFS = [f"EPUCK{i}" for i in range(NUM_ROBOTS)]

# --- dividing wall -----------------------------------------------------------
EPUCK_DIAMETER = 0.074
ARENA_SIZE_X = 2.0
ARENA_SIZE_Y = 3.0
WALL_Y = 0.0
WALL_THICKNESS = 0.05
WALL_HEIGHT = 0.1
HOLE_WIDTH = 1.5 * EPUCK_DIAMETER

# --- random robot placement --------------------------------------------------
SPAWN_MARGIN = 0.12
WALL_CLEARANCE = 0.15
MIN_SEPARATION = EPUCK_DIAMETER + 0.04

# --- Webots setup ------------------------------------------------------------
robot = Supervisor()
timestep = int(robot.getBasicTimeStep())
rng = random.Random()

robot_nodes = [robot.getFromDef(d) for d in ROBOT_DEFS]
missing = [d for d, n in zip(ROBOT_DEFS, robot_nodes) if n is None]
if missing:
    raise RuntimeError(f"Missing robot DEF: {missing}")


def random_pose(existing):
    x_lo, x_hi = -ARENA_SIZE_X / 2 + SPAWN_MARGIN, ARENA_SIZE_X / 2 - SPAWN_MARGIN
    y_lo, y_hi = -ARENA_SIZE_Y / 2 + SPAWN_MARGIN, -WALL_CLEARANCE
    x = y = 0.0
    for _ in range(2000):
        x = rng.uniform(x_lo, x_hi)
        y = rng.uniform(y_lo, y_hi)
        if all((x - ex) ** 2 + (y - ey) ** 2 >= MIN_SEPARATION ** 2
               for ex, ey in existing):
            break
    return x, y


def place_robots():
    placed = []
    for n in robot_nodes:
        x, y = random_pose(placed)
        placed.append((x, y))
        theta = rng.uniform(-math.pi, math.pi)
        n.getField("translation").setSFVec3f([x, y, 0.0])
        n.getField("rotation").setSFRotation([0.0, 0.0, 1.0, theta])
        n.resetPhysics()


def hole_centers(num_holes):
    half = ARENA_SIZE_X / 2.0
    margin = HOLE_WIDTH / 2.0
    lo, hi = -half + margin, half - margin
    min_sep = 2 * HOLE_WIDTH
    for _ in range(5000):
        centers = sorted(rng.uniform(lo, hi) for _ in range(num_holes))
        if all(centers[i + 1] - centers[i] >= min_sep
               for i in range(num_holes - 1)):
            return centers
    cell = ARENA_SIZE_X / num_holes
    return [-half + (i + 0.5) * cell for i in range(num_holes)]


def wall_segments(num_holes):
    half = ARENA_SIZE_X / 2.0
    holes = [(c - HOLE_WIDTH / 2.0, c + HOLE_WIDTH / 2.0)
             for c in hole_centers(num_holes)]
    segments = []
    cur = -half
    for hole_start, hole_end in holes:
        if hole_start > cur + 1e-6:
            segments.append((cur, hole_start))
        cur = max(cur, hole_end)
    if cur < half - 1e-6:
        segments.append((cur, half))
    return segments


wall_nodes = []

def build_wall():
    children = robot.getRoot().getField("children")
    for idx, (x0, x1) in enumerate(wall_segments(NUM_HOLES)):
        length = x1 - x0
        cx = (x0 + x1) / 2.0
        box = f"Box {{ size {length:.4f} {WALL_THICKNESS} {WALL_HEIGHT} }}"
        node_str = (
            f'Solid {{ translation {cx:.4f} {WALL_Y} {WALL_HEIGHT / 2:.4f} '
            f'children [ Shape {{ appearance PBRAppearance {{ '
            f'baseColor 0.5 0.5 0.55 roughness 1 metalness 0 }} '
            f'geometry {box} }} ] '
            f'name "wall_segment_{idx}" boundingObject {box} }}'
        )
        idx_before = children.getCount()
        children.importMFNodeFromString(-1, node_str)
        wall_nodes.append(children.getMFNode(idx_before))
    print(f"[supervisor] built dividing wall with {NUM_HOLES} hole(s)", flush=True)


# --- start-up ----------------------------------------------------------------
build_wall()
place_robots()

while robot.step(timestep) != -1:
    pass
