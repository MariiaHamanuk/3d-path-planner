#!/usr/bin/env python3
"""Aggregates planner_benchmark's CSV per map and global planner, over all scenes in it.

Prints two Markdown tables (ready to paste into slides or docs) and writes them as CSV:
1. per (planner, map): how many scenes it arrived in, and the mean over the scenes of the main
   times (global plan, local cycle, one clearance check, mapping, planning, everything);
2. per planner: how many times faster the ESDF is than the log-odds map, as the geometric mean of
   the per-scene ratios log_odds / esdf (above 1: the ESDF is faster; below 1: it is slower), and a
   last row over every planner and scene.

Usage: summarize_benchmark.py [csv] [summary_csv]
  csv          planner_benchmark's results (default benchmark.csv)
  summary_csv  where to write the tables (default: <csv>_summary.csv)
"""
import argparse
import csv
import math
import sys
from collections import defaultdict
from pathlib import Path

# (title, how to get the value from a row)
MEANS = [
    ("global plan ms", lambda r: r["plan_median_ms"]),
    ("local cycle ms", lambda r: r["cycle_median_ms"]),
    ("local cycle p95 ms", lambda r: r["cycle_p95_ms"]),
    ("check ns", lambda r: r["check_ns"]),
    ("planning total ms", lambda r: r["plan_total_ms"] + r["local_total_ms"]),
    ("mapping total ms", lambda r: r["mapping_total_ms"]),
    ("compute total ms", lambda r: r["compute_total_ms"]),
]
RATIOS = [
    ("clearance check", lambda r: r["check_ns"]),
    ("local cycle", lambda r: r["cycle_median_ms"]),
    ("global plan", lambda r: r["plan_median_ms"]),
    ("planning total", lambda r: r["plan_total_ms"] + r["local_total_ms"]),
    ("mapping total", lambda r: r["mapping_total_ms"]),
    ("compute total", lambda r: r["compute_total_ms"]),
]
NUMERIC = ["plan_median_ms", "cycle_median_ms", "cycle_p95_ms", "check_ns", "plan_total_ms", "local_total_ms", "mapping_total_ms",
           "compute_total_ms"]


def geometric_mean(values):
    values = [v for v in values if v > 0 and math.isfinite(v)]
    return math.exp(sum(math.log(v) for v in values) / len(values)) if values else float("nan")


def markdown(header, rows):
    lines = ["| " + " | ".join(header) + " |", "|" + "|".join("---" for _ in header) + "|"]
    lines += ["| " + " | ".join(row) + " |" for row in rows]
    return "\n".join(lines)


def main(argv):
    parser = argparse.ArgumentParser(description="Aggregates planner_benchmark's CSV per map and global planner.")
    parser.add_argument("csv", nargs="?", default="benchmark.csv", type=Path)
    parser.add_argument("summary_csv", nargs="?", type=Path)
    args = parser.parse_args(argv)
    summary_path = args.summary_csv or args.csv.with_name(args.csv.stem + "_summary.csv")

    with args.csv.open() as f:
        rows = list(csv.DictReader(f))
    if not rows:
        print(f"{args.csv} has no rows", file=sys.stderr)
        return 1
    for r in rows:
        for key in NUMERIC:
            r[key] = float(r[key])
        r["arrived"] = r["arrived"] == "1"

    planners = list(dict.fromkeys(r["planner"] for r in rows))
    maps = list(dict.fromkeys(r["map"] for r in rows))
    groups = defaultdict(list)  # (planner, map) -> rows, one per scene
    for r in rows:
        groups[(r["planner"], r["map"])].append(r)

    # 1. Means per planner and map.
    header = ["planner", "map", "arrived"] + [title for title, _ in MEANS]
    table = []
    for planner in planners:
        for map_name in maps:
            group = groups.get((planner, map_name))
            if not group:
                continue
            means = [sum(value(r) for r in group) / len(group) for _, value in MEANS]
            table.append([planner, map_name, f"{sum(r['arrived'] for r in group)}/{len(group)}"] + [f"{m:.3g}" for m in means])
    scenes = sorted({r["scene"] for r in rows})
    print(f"Means over {len(scenes)} scene(s): {', '.join(scenes)}\n")
    print(markdown(header, table))

    # 2. ESDF speed-up per planner: geometric mean over the scenes of log_odds / esdf.
    ratio_table = []
    if "log_odds" in maps and "esdf" in maps:
        by_key = {(r["scene"], r["planner"], r["map"]): r for r in rows}
        all_ratios = defaultdict(list)
        ratio_header = ["planner"] + [title for title, _ in RATIOS]
        for planner in planners + ["all planners"]:
            cells = [planner]
            for title, value in RATIOS:
                if planner == "all planners":
                    ratio = geometric_mean(all_ratios[title])
                else:
                    ratios = []
                    for scene in scenes:
                        slow, fast = by_key.get((scene, planner, "log_odds")), by_key.get((scene, planner, "esdf"))
                        if slow and fast and value(fast) > 0:
                            ratios.append(value(slow) / value(fast))
                    all_ratios[title] += ratios
                    ratio = geometric_mean(ratios)
                cells.append(f"{ratio:.2f}x")
            ratio_table.append(cells)
        print("\nESDF speed-up (log_odds time / esdf time, geometric mean over scenes; above 1x = ESDF faster):\n")
        print(markdown(ratio_header, ratio_table))

    with summary_path.open("w", newline="") as f:
        writer = csv.writer(f)
        writer.writerow(header)
        writer.writerows(table)
        if ratio_table:
            writer.writerow([])
            writer.writerow(["speed-up"] + [title for title, _ in RATIOS])
            writer.writerows(ratio_table)
    print(f"\nwrote {summary_path}")
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
