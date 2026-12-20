#!/usr/bin/env python3
"""Draws the synthetic benchmark (planner_benchmark's CSV) as grouped bar charts.

For every scene and metric: the global planners on the x axis, one bar per map (log_odds, esdf).
One PNG per metric, each with a panel per scene.

Usage: plot_benchmark.py [csv] [out_dir] [--metrics a,b]
  csv      planner_benchmark's results (default benchmark.csv)
  out_dir  where to save the PNGs (default benchmark_plots)
  metrics  CSV columns to draw (default compute_total_ms,mapping_total_ms,plan_total_ms,
           local_total_ms,check_ns,checks,flight_time_s)
"""
import argparse
import csv
import sys
from collections import defaultdict
from pathlib import Path

DEFAULT_METRICS = ["compute_total_ms", "mapping_total_ms", "plan_total_ms", "local_total_ms", "check_ns", "checks", "flight_time_s"]
MAP_COLORS = {"log_odds": "#4C72B0", "esdf": "#DD8452"}


def main(argv):
    parser = argparse.ArgumentParser(description="Draws planner_benchmark's CSV as grouped bar charts.")
    parser.add_argument("csv", nargs="?", default="benchmark.csv", type=Path)
    parser.add_argument("out_dir", nargs="?", default="benchmark_plots", type=Path)
    parser.add_argument("--metrics", default=",".join(DEFAULT_METRICS), help="comma-separated CSV columns")
    args = parser.parse_args(argv)
    csv_path, out_dir = args.csv, args.out_dir
    metrics = [m for m in args.metrics.split(",") if m]

    try:
        import matplotlib

        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
    except ImportError:
        print("matplotlib is missing: install it with `pip install matplotlib` (or `apt install python3-matplotlib`)", file=sys.stderr)
        return 1

    with csv_path.open() as f:
        rows = list(csv.DictReader(f))
    if not rows:
        print(f"{csv_path} has no rows", file=sys.stderr)
        return 1

    scenes = list(dict.fromkeys(r["scene"] for r in rows))
    planners = list(dict.fromkeys(r["planner"] for r in rows))
    maps = list(dict.fromkeys(r["map"] for r in rows))
    values = defaultdict(dict)  # (scene, metric) -> {(map, planner): value}
    arrived = {}
    for r in rows:
        arrived[(r["scene"], r["map"], r["planner"])] = r["arrived"] == "1"
        for metric in metrics:
            if metric not in r:
                print(f"no column {metric} in {csv_path}", file=sys.stderr)
                return 1
            values[(r["scene"], metric)][(r["map"], r["planner"])] = float(r[metric])

    out_dir.mkdir(parents=True, exist_ok=True)
    width = 0.8 / len(maps)
    for metric in metrics:
        fig, axes = plt.subplots(1, len(scenes), figsize=(4.5 * len(scenes), 4), squeeze=False)
        for ax, scene in zip(axes[0], scenes):
            for k, map_name in enumerate(maps):
                xs = [i + (k - (len(maps) - 1) / 2) * width for i in range(len(planners))]
                ys = [values[(scene, metric)].get((map_name, p), 0.0) for p in planners]
                bars = ax.bar(xs, ys, width, label=map_name, color=MAP_COLORS.get(map_name))
                for bar, planner in zip(bars, planners):
                    if not arrived.get((scene, map_name, planner), True):
                        bar.set_hatch("//")  # did not arrive
            ax.set_title(scene)
            ax.set_xticks(range(len(planners)))
            ax.set_xticklabels(planners, rotation=45, ha="right")
            ax.grid(axis="y", alpha=0.3)
        axes[0][0].set_ylabel(metric)
        axes[0][0].legend()
        fig.suptitle(f"{metric} (hatched: did not arrive)")
        fig.tight_layout()
        path = out_dir / f"{metric}.png"
        fig.savefig(path, dpi=120)
        plt.close(fig)
        print(f"wrote {path}")
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
