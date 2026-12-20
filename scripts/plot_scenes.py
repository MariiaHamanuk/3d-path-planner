#!/usr/bin/env python3
"""Draws the obstacle maps of the benchmark scenes and the bounds the planners search.

Reads the file planner_benchmark writes with --scenes-csv. One PNG per scene, with two panels:
- top view (x-y): the boxes shaded by their top, labelled with their heights (z ranges for boxes
  that do not start on the ground), the start, the goal and the search bounds;
- side view (x-z): every box seen from the side, half transparent, so overlapping boxes look darker
  and an opening between them lighter, with the search bounds' floor and ceiling.

Usage: plot_scenes.py scenes.csv [out_dir]
  scenes.csv  planner_benchmark --scenes-csv output
  out_dir     where to save the PNGs (default benchmark_plots/scenes)
"""
import argparse
import csv
import sys
from collections import defaultdict
from pathlib import Path


def main(argv):
    parser = argparse.ArgumentParser(description="Draws the obstacle maps of the benchmark scenes and their search bounds.")
    parser.add_argument("scenes", type=Path)
    parser.add_argument("out_dir", nargs="?", default="benchmark_plots/scenes", type=Path)
    args = parser.parse_args(argv)

    try:
        import matplotlib

        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        from matplotlib import cm, colors
        from matplotlib.patches import Rectangle
    except ImportError:
        print("matplotlib is missing: install it with `pip install matplotlib` (or `apt install python3-matplotlib`)", file=sys.stderr)
        return 1

    scenes = defaultdict(lambda: {"boxes": [], "start": None, "goal": None, "bounds": None})
    with args.scenes.open() as f:
        for r in csv.DictReader(f):
            scene = scenes[r["scene"]]
            values = [float(r[k]) for k in ("x0", "y0", "z0", "x1", "y1", "z1")]
            if r["kind"] == "box":
                scene["boxes"].append(values)
            elif r["kind"] in ("start", "goal"):
                scene[r["kind"]] = values[:3]
            elif r["kind"] == "bounds":
                scene["bounds"] = values

    args.out_dir.mkdir(parents=True, exist_ok=True)
    max_height = max((b[5] for s in scenes.values() for b in s["boxes"]), default=1.0)
    shade = colors.Normalize(vmin=0.0, vmax=max_height)
    for name, scene in scenes.items():
        start, goal = scene["start"], scene["goal"]
        bx0, by0, bz0, bx1, by1, bz1 = scene["bounds"]
        fig, (top, side) = plt.subplots(1, 2, figsize=(14, 6.5), gridspec_kw={"width_ratios": [1, 1.1]})

        # Top view: boxes on the same footprint (stacked) share one label with their z ranges.
        footprints = defaultdict(list)
        for x0, y0, z0, x1, y1, z1 in scene["boxes"]:
            footprints[(x0, y0, x1, y1)].append((z0, z1))
        for (x0, y0, x1, y1), spans in footprints.items():
            top_z = max(z1 for _, z1 in spans)
            top.add_patch(Rectangle((x0, y0), x1 - x0, y1 - y0, facecolor=cm.Greys(0.25 + 0.6 * shade(top_z)), edgecolor="black", linewidth=0.8))
            label = ", ".join(f"{z1:g} m" if z0 == 0 else f"{z0:g}-{z1:g} m" for z0, z1 in sorted(spans))
            if len(spans) > 1 or spans[0][0] != 0:  # stacked or raised boxes: the z range does not fit inside, put it beside
                top.text(x1 + 0.5, (y0 + y1) / 2, label, ha="left", va="center", fontsize=7, color="black",
                         bbox={"facecolor": "white", "edgecolor": "none", "alpha": 0.8, "pad": 1})
            else:
                top.text((x0 + x1) / 2, (y0 + y1) / 2, label, ha="center", va="center", fontsize=7, rotation=90 if y1 - y0 > 3 * (x1 - x0) else 0,
                         color="white" if shade(top_z) > 0.5 else "black")
        top.add_patch(Rectangle((bx0, by0), bx1 - bx0, by1 - by0, fill=False, edgecolor="blue", linestyle="--", linewidth=1.2,
                                label="search bounds"))
        top.plot(start[0], start[1], "o", color="green", markersize=9, label=f"start (z {start[2]:g} m)")
        top.plot(goal[0], goal[1], "*", color="red", markersize=14, label=f"goal (z {goal[2]:g} m)")
        top.set_aspect("equal")
        top.set_xlim(bx0 - 2, bx1 + 2)
        top.set_ylim(by0 - 2, by1 + 2)
        top.set_xlabel("x (east), m")
        top.set_ylabel("y (north), m")
        top.grid(alpha=0.3)
        top.set_title("top view (labels: box heights)", fontsize=10)
        top.legend(fontsize=8, loc="upper left")

        # Side view: every box from the side, half transparent.
        for x0, y0, z0, x1, y1, z1 in scene["boxes"]:
            side.add_patch(Rectangle((x0, z0), x1 - x0, z1 - z0, facecolor="black", alpha=0.3, edgecolor="black", linewidth=0.6))
        side.add_patch(Rectangle((bx0, bz0), bx1 - bx0, bz1 - bz0, fill=False, edgecolor="blue", linestyle="--", linewidth=1.2,
                                 label=f"search bounds (z {bz0:g}-{bz1:g} m)"))
        side.plot(start[0], start[2], "o", color="green", markersize=9)
        side.plot(goal[0], goal[2], "*", color="red", markersize=14)
        side.set_xlim(bx0 - 2, bx1 + 2)
        side.set_ylim(0, max(bz1, max_height) + 2)
        side.set_xlabel("x (east), m")
        side.set_ylabel("z (up), m")
        side.grid(alpha=0.3)
        side.set_title("side view (all boxes, half transparent: darker = more boxes behind each other)", fontsize=10)
        side.legend(fontsize=8, loc="upper left")

        fig.suptitle(name)
        fig.tight_layout()
        path = args.out_dir / f"{name}.png"
        fig.savefig(path, dpi=110)
        plt.close(fig)
        print(f"wrote {path}")
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
