#!/usr/bin/env python3
"""Analysis of wall-crossing batch results -> stats + report figures.

Usage: python3 analyze.py [results/results.csv]
Writes figures to experiments/figures/ and prints a summary table.
"""

import os
import sys
from collections import defaultdict

import csv
import statistics

HERE = os.path.dirname(os.path.abspath(__file__))
CSV_PATH = sys.argv[1] if len(sys.argv) > 1 else os.path.join(
    HERE, "results", "results.csv")
FIG_DIR = os.path.join(HERE, "figures")


def load():
    rows = []
    with open(CSV_PATH) as f:
        for r in csv.DictReader(f):
            rows.append({
                "seed": int(r["seed"]), "n": int(r["n"]), "k": int(r["k"]),
                "algo": r["algo"], "status": r["status"],
                "time": float(r["completion_time"]),
            })
    return rows


def main():
    rows = load()
    ok = [r for r in rows if r["status"] == "ok"]
    print(f"{len(rows)} runs, {len(ok)} completed, "
          f"{len(rows) - len(ok)} timeouts\n")

    groups = defaultdict(list)
    for r in ok:
        groups[(r["n"], r["k"], r["algo"])].append(r["time"])

    print(f"{'n':>3} {'k':>3} {'algo':>4} {'runs':>4} {'mean':>8} "
          f"{'std':>7} {'min':>7} {'max':>7}")
    for key in sorted(groups):
        ts = groups[key]
        std = statistics.stdev(ts) if len(ts) > 1 else 0.0
        print(f"{key[0]:>3} {key[1]:>3} {key[2]:>4} {len(ts):>4} "
              f"{statistics.mean(ts):>8.1f} {std:>7.1f} "
              f"{min(ts):>7.1f} {max(ts):>7.1f}")

    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
    except ImportError:
        print("\nmatplotlib not installed -- skipping figures "
              "(pip3 install matplotlib)")
        return

    os.makedirs(FIG_DIR, exist_ok=True)

    # Figure 1: completion time vs k, per algorithm (n = 8)
    fig, ax = plt.subplots(figsize=(5, 3.2))
    for algo, color in (("A", "#999999"), ("B", "#2266cc"),
                        ("C", "#cc7722")):
        ks = sorted({r["k"] for r in ok})
        means, stds = [], []
        for k in ks:
            ts = [r["time"] for r in ok
                  if r["k"] == k and r["algo"] == algo and r["n"] == 8]
            means.append(statistics.mean(ts) if ts else float("nan"))
            stds.append(statistics.stdev(ts) if len(ts) > 1 else 0)
        label = {"A": "A: baseline (no comms)",
                 "B": "B: dispersion + mutex",
                 "C": "C: B + recruitment"}[algo]
        ax.errorbar(ks, means, yerr=stds, marker="o", capsize=3,
                    color=color, label=label)
    ax.set_xlabel("number of holes k")
    ax.set_ylabel("completion time [s]")
    ax.set_title("n = 8 robots")
    ax.legend(fontsize=8)
    fig.tight_layout()
    fig.savefig(os.path.join(FIG_DIR, "time_vs_k.png"), dpi=200)

    # Figure 2: completion time vs n, per algorithm (k = 3)
    fig, ax = plt.subplots(figsize=(5, 3.2))
    for algo, color in (("A", "#999999"), ("B", "#2266cc"),
                        ("C", "#cc7722")):
        ns = sorted({r["n"] for r in ok})
        means, stds = [], []
        for n in ns:
            ts = [r["time"] for r in ok
                  if r["n"] == n and r["algo"] == algo and r["k"] == 3]
            means.append(statistics.mean(ts) if ts else float("nan"))
            stds.append(statistics.stdev(ts) if len(ts) > 1 else 0)
        label = {"A": "A: baseline (no comms)",
                 "B": "B: dispersion + mutex",
                 "C": "C: B + recruitment"}[algo]
        ax.errorbar(ns, means, yerr=stds, marker="o", capsize=3,
                    color=color, label=label)
    ax.set_xlabel("number of robots n")
    ax.set_ylabel("completion time [s]")
    ax.set_title("k = 3 holes")
    ax.legend(fontsize=8)
    fig.tight_layout()
    fig.savefig(os.path.join(FIG_DIR, "time_vs_n.png"), dpi=200)
    print(f"\nFigures written to {FIG_DIR}/")


if __name__ == "__main__":
    main()
