#!/bin/bash
# Builds path3d (optimized) and flies the whole system (mapper, global and local planner) through
# the benchmark scenes on synthetic data: every global planner on the log-odds map and on the ESDF.
# No simulation is needed: run it in the container. It prints a table per scene and writes every
# row (scene, map, planner) to a CSV file. Then it prints the means per map and planner over the
# scenes, and the ESDF's speed-up per planner, as Markdown tables (also in <csv>_summary.csv).
#
# Usage: run_benchmark.sh [-n|--no-build] [-p|--plot] [planner_benchmark options]
#   -n skips the build (it still builds when nothing was built yet).
#   -p draws the CSV with scripts/plot_benchmark.py into benchmark_plots/, and the scenes' obstacle
#      maps and search bounds (scripts/plot_scenes.py) into benchmark_plots/scenes/ (needs matplotlib).
#   planner_benchmark options (all optional):
#     --csv PATH  --scenes a,b  --planners a,b  --maps log_odds,esdf
#     --resolution M  --margin M  --max-distance M  --runs N
#   Example: run_benchmark.sh -p --planners astar,theta,rrt_connect --margin 1.5 --max-distance 3

set -e

ROOT=$(realpath "$(dirname "$(readlink -f "$0")")/..")
cd "$ROOT"

BUILD=1
PLOT=0
CSV="benchmark.csv"
ARGS=()
while [[ $# -gt 0 ]]; do
    case "$1" in
        -n|--no-build) BUILD=0; shift ;;
        -p|--plot) PLOT=1; shift ;;
        --csv) CSV="$2"; shift 2 ;;
        *) ARGS+=("$1"); shift ;;
    esac
done

source /opt/ros/jazzy/setup.bash

if [[ $BUILD -eq 1 || ! -f install/setup.bash ]]; then
    colcon build --base-paths 3dpath --packages-select path3d --cmake-args -DCMAKE_BUILD_TYPE=Release
fi
source install/setup.bash

PATHS="${CSV%.csv}_paths.csv"
SCENES="${CSV%.csv}_scenes.csv"
ros2 run path3d planner_benchmark --csv "$CSV" --paths "$PATHS" --scenes-csv "$SCENES" "${ARGS[@]}"

# Means per map and planner over the scenes, and the ESDF's speed-up per planner (Markdown tables).
python3 scripts/summarize_benchmark.py "$CSV"

if [[ $PLOT -eq 1 ]]; then
    python3 scripts/plot_benchmark.py "$CSV" benchmark_plots
    python3 scripts/plot_scenes.py "$SCENES" benchmark_plots/scenes
fi
