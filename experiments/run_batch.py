#!/usr/bin/env python3
"""Batch experiment runner for the Wall Crossing Challenge.

Runs Webots headless over a grid of (n robots, k holes, algorithm) x seeds
and collects one CSV row per run (written by the arena supervisor).

Usage:
    python3 run_batch.py                       # full grid, 10 seeds
    python3 run_batch.py --quick               # small smoke grid, 3 seeds
    python3 run_batch.py --n 8 --k 3 --algo B --seeds 5
"""

import argparse
import itertools
import os
import subprocess
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
WORLD = os.path.join(HERE, "..", "wall_crossing", "worlds", "wall_crossing.wbt")
RESULTS = os.path.join(HERE, "results", "results.csv")
WEBOTS = os.environ.get(
    "WEBOTS", "/Applications/Webots.app/Contents/MacOS/webots")


def run_one(n, k, algo, seed, timeout_sim=600, timeout_wall=1800):
    env = dict(os.environ)
    env.update({
        "WC_N": str(n), "WC_K": str(k), "WC_ALGO": algo,
        "WC_SEED": str(seed), "WC_TIMEOUT": str(timeout_sim),
        "WC_BATCH": "1", "WC_LOG": RESULTS,
    })
    cmd = [WEBOTS, "--batch", "--mode=fast", "--no-rendering",
           "--stdout", "--stderr", WORLD]
    t0 = time.time()
    try:
        proc = subprocess.run(cmd, env=env, capture_output=True, text=True,
                              timeout=timeout_wall)
        ok = proc.returncode == 0
    except subprocess.TimeoutExpired:
        ok = False
    print(f"  n={n} k={k} algo={algo} seed={seed}: "
          f"{'ok' if ok else 'TIMEOUT/FAIL'} ({time.time() - t0:.0f}s wall)",
          flush=True)
    return ok


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--quick", action="store_true")
    ap.add_argument("--n", type=int, nargs="*", default=None)
    ap.add_argument("--k", type=int, nargs="*", default=None)
    ap.add_argument("--algo", nargs="*", default=None)
    ap.add_argument("--seeds", type=int, default=None)
    args = ap.parse_args()

    if args.quick:
        ns, ks, algos, seeds = [8], [3], ["A", "B"], 3
    else:
        ns = args.n or [6, 8, 10]
        ks = args.k or [2, 3, 4]
        algos = args.algo or ["A", "B", "C"]
        seeds = args.seeds or 10

    os.makedirs(os.path.dirname(RESULTS), exist_ok=True)
    grid = list(itertools.product(ns, ks, algos, range(1, seeds + 1)))
    print(f"Running {len(grid)} simulations -> {RESULTS}")
    fails = 0
    for i, (n, k, algo, seed) in enumerate(grid, 1):
        print(f"[{i}/{len(grid)}]", flush=True)
        if not run_one(n, k, algo, seed):
            fails += 1
    print(f"Done. {len(grid) - fails}/{len(grid)} successful runs.")
    sys.exit(1 if fails else 0)


if __name__ == "__main__":
    main()
