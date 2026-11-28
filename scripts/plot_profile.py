#!/usr/bin/env python3
"""Plot profiling CSVs from data/ comparing short (-50, -50, 5) and long (100, 100, 5) runs.

Usage:
    python3 scripts/plot_profile.py [data_dir] [out_dir]
"""

import csv
import re
import sys
from collections import defaultdict
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

ALGO_ORDER = ["astar", "theta", "dijkstra", "rrt", "rrt_connect", "rrt_star"]
ALGO_LABELS = {
    "astar": "A*",
    "theta": "Lazy Theta*",
    "dijkstra": "Dijkstra",
    "rrt": "RRT",
    "rrt_connect": "RRT-Connect",
    "rrt_star": "RRT*",
}
RUN_LABELS = {
    "short": "Short run (-50, -50, 5)",
    "long": "Long run (100, 100, 5)",
}


def parse_filename(path: Path) -> tuple[str, str]:
    """Return (run_kind, algo) from e.g. 'city_rrt_connect_1-short.csv'."""
    stem = path.stem
    if stem.endswith("-short"):
        run_kind = "short"
        stem = stem[: -len("-short")]
    else:
        run_kind = "long"

    stem = re.sub(r"_\d+$", "", stem)
    # Strip leading '<world>_' prefix
    _, _, algo = stem.partition("_")
    return run_kind, (algo or stem)


def load_data(data_dir: Path):
    """Load CSVs into data[run_kind][algo][func] = list of (start_s, duration_us)."""
    data = defaultdict(lambda: defaultdict(lambda: defaultdict(list)))
    for csv_path in sorted(data_dir.glob("*.csv")):
        run_kind, algo = parse_filename(csv_path)
        with csv_path.open(newline="") as f:
            reader = csv.DictReader(f)
            for row in reader:
                try:
                    func = row["func"]
                    dur_us = float(row["duration_us"])
                    start_s = float(row["start_s"])
                except (KeyError, ValueError):
                    continue
                data[run_kind][algo][func].append((start_s, dur_us))
    return data


def ordered_algos(algos) -> list[str]:
    present = set(algos)
    ordered = [a for a in ALGO_ORDER if a in present]
    ordered += sorted(present - set(ordered))
    return ordered


def stats_ms(samples: list[tuple[float, float]]) -> dict[str, float]:
    vals = np.array([d for _, d in samples], dtype=float) / 1000.0
    return {
        "count": len(vals),
        "min": float(np.min(vals)),
        "mean": float(np.mean(vals)),
        "median": float(np.median(vals)),
        "p95": float(np.percentile(vals, 95)),
        "max": float(np.max(vals)),
    }


def print_summary(data):
    for run_kind in ("short", "long"):
        if run_kind not in data:
            continue
        print(f"\n=== {RUN_LABELS[run_kind]} ===")
        print(f"  {'algo':<14} {'func':<30} {'n':>6} {'min ms':>9} {'avg ms':>9} {'med ms':>9} {'p95 ms':>9} {'max ms':>9}")
        for algo in ordered_algos(data[run_kind].keys()):
            for func in sorted(data[run_kind][algo].keys()):
                s = stats_ms(data[run_kind][algo][func])
                print(
                    f"  {algo:<14} {func:<30} {s['count']:>6} "
                    f"{s['min']:>9.3f} {s['mean']:>9.3f} {s['median']:>9.3f} {s['p95']:>9.3f} {s['max']:>9.3f}"
                )


def plot_global_planners(data, out_dir: Path):
    run_kinds = [k for k in ("short", "long") if k in data]
    fig, axes = plt.subplots(1, len(run_kinds), figsize=(7 * len(run_kinds), 5), squeeze=False)

    for ax, run_kind in zip(axes[0], run_kinds):
        algos = ordered_algos(data[run_kind].keys())
        labels, mins, avgs, meds, maxs = [], [], [], [], []
        for algo in algos:
            samples = [
                item
                for func, items in data[run_kind][algo].items()
                if func.startswith("global_planner::")
                for item in items
            ]
            if not samples:
                continue
            s = stats_ms(samples)
            labels.append(ALGO_LABELS.get(algo, algo))
            mins.append(s["min"])
            avgs.append(s["mean"])
            meds.append(s["median"])
            maxs.append(s["max"])

        x = np.arange(len(labels))
        w = 0.25
        ax.bar(x - w, mins, w, label="min")
        ax.bar(x, avgs, w, label="avg")
        ax.bar(x + w, maxs, w, label="max")
        ax.scatter(x, meds, color="black", zorder=5, s=28, label="median")

        ax.set_yscale("log")
        ax.set_xticks(x)
        ax.set_xticklabels(labels, rotation=15, ha="right")
        ax.set_ylabel("Execution time (ms, log scale)")
        ax.set_title(f"Global Planners — {RUN_LABELS[run_kind]}")
        ax.grid(axis="y", linestyle="--", alpha=0.4)
        ax.legend()

    fig.tight_layout()
    fig.savefig(out_dir / "global_planners.png", dpi=150)
    plt.close(fig)


def plot_global_planners_box(data, out_dir: Path):
    run_kinds = [k for k in ("short", "long") if k in data]
    fig, axes = plt.subplots(1, len(run_kinds), figsize=(7 * len(run_kinds), 5), squeeze=False)

    for ax, run_kind in zip(axes[0], run_kinds):
        algos = ordered_algos(data[run_kind].keys())
        labels, groups = [], []
        for algo in algos:
            vals = [
                d / 1000.0
                for func, items in data[run_kind][algo].items()
                if func.startswith("global_planner::")
                for _, d in items
            ]
            if not vals:
                continue
            labels.append(ALGO_LABELS.get(algo, algo))
            groups.append(vals)

        ax.boxplot(groups, tick_labels=labels, showmeans=True)
        ax.set_yscale("log")
        ax.tick_params(axis="x", rotation=15)
        ax.set_ylabel("Execution time (ms, log scale)")
        ax.set_title(f"Global Planners Distribution — {RUN_LABELS[run_kind]}")
        ax.grid(axis="y", linestyle="--", alpha=0.4)

    fig.tight_layout()
    fig.savefig(out_dir / "global_planners_box.png", dpi=150)
    plt.close(fig)


def plot_local_planner(data, out_dir: Path):
    run_kinds = [k for k in ("short", "long") if k in data]
    funcs = ["local_planner::plan", "local_planner::take_route", "local_planner::follow"]
    fig, axes = plt.subplots(len(funcs), len(run_kinds), figsize=(7 * len(run_kinds), 4 * len(funcs)), squeeze=False)

    for row_idx, func in enumerate(funcs):
        for col_idx, run_kind in enumerate(run_kinds):
            ax = axes[row_idx][col_idx]
            algos = ordered_algos(data[run_kind].keys())
            labels, mins, avgs, p95s, maxs = [], [], [], [], []
            for algo in algos:
                samples = data[run_kind][algo].get(func, [])
                if not samples:
                    continue
                s = stats_ms(samples)
                labels.append(ALGO_LABELS.get(algo, algo))
                mins.append(s["min"])
                avgs.append(s["mean"])
                p95s.append(s["p95"])
                maxs.append(s["max"])

            x = np.arange(len(labels))
            w = 0.2
            ax.bar(x - 1.5 * w, mins, w, label="min")
            ax.bar(x - 0.5 * w, avgs, w, label="avg")
            ax.bar(x + 0.5 * w, p95s, w, label="p95")
            ax.bar(x + 1.5 * w, maxs, w, label="max")

            ax.set_yscale("log")
            ax.set_xticks(x)
            ax.set_xticklabels(labels, rotation=15, ha="right")
            ax.set_ylabel("Time (ms, log)")
            ax.set_title(f"{func} — {RUN_LABELS[run_kind]}")
            ax.grid(axis="y", linestyle="--", alpha=0.4)
            if row_idx == 0 and col_idx == 0:
                ax.legend()

    fig.tight_layout()
    fig.savefig(out_dir / "local_planner.png", dpi=150)
    plt.close(fig)


def plot_mapper(data, out_dir: Path):
    run_kinds = [k for k in ("short", "long") if k in data]
    funcs = ["mapper::integrate", "mapper::make_diff", "mapper::make_keyframe"]
    fig, axes = plt.subplots(1, len(run_kinds), figsize=(6.5 * len(run_kinds), 4.5), squeeze=False)

    for ax, run_kind in zip(axes[0], run_kinds):
        labels, mins, avgs, p95s, maxs = [], [], [], [], []
        for func in funcs:
            samples = [
                item
                for algo in data[run_kind]
                for item in data[run_kind][algo].get(func, [])
            ]
            if not samples:
                continue
            s = stats_ms(samples)
            labels.append(func.replace("mapper::", ""))
            mins.append(s["min"])
            avgs.append(s["mean"])
            p95s.append(s["p95"])
            maxs.append(s["max"])

        x = np.arange(len(labels))
        w = 0.2
        ax.bar(x - 1.5 * w, mins, w, label="min")
        ax.bar(x - 0.5 * w, avgs, w, label="avg")
        ax.bar(x + 0.5 * w, p95s, w, label="p95")
        ax.bar(x + 1.5 * w, maxs, w, label="max")

        ax.set_yscale("log")
        ax.set_xticks(x)
        ax.set_xticklabels(labels)
        ax.set_ylabel("Time (ms, log scale)")
        ax.set_title(f"Mapper — {RUN_LABELS[run_kind]}")
        ax.grid(axis="y", linestyle="--", alpha=0.4)
        ax.legend()

    fig.tight_layout()
    fig.savefig(out_dir / "mapper.png", dpi=150)
    plt.close(fig)


def main():
    root = Path(__file__).resolve().parent.parent
    data_dir = Path(sys.argv[1]) if len(sys.argv) > 1 else root / "data"
    out_dir = Path(sys.argv[2]) if len(sys.argv) > 2 else data_dir / "plots"
    out_dir.mkdir(parents=True, exist_ok=True)

    data = load_data(data_dir)
    if not data:
        print(f"No CSV files found in {data_dir}", file=sys.stderr)
        sys.exit(1)

    print_summary(data)
    plot_global_planners(data, out_dir)
    plot_global_planners_box(data, out_dir)
    plot_local_planner(data, out_dir)
    plot_mapper(data, out_dir)
    print(f"\nSaved plots to {out_dir}/")


if __name__ == "__main__":
    main()
