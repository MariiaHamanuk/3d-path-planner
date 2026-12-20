# Synthetic benchmark {#synthetic_benchmark}

Every global planner flies every scene with mapping and `TrajectoryLocalPlanner` in the loop, on the log-odds map and on the ESDF, without Gazebo (`3dpath/benchmark/`). Margin 1 m, voxel 0.5 m.

```bash
./scripts/run_benchmark.sh -p   # in the container
```

## Scenes {#synthetic_benchmark_scenes}

Dashed blue: the box the global planners search.

![](open_field.png)
![](wall.png)
![](window.png)
![](low_passage.png)
![](city_ceiling.png)

## Results {#synthetic_benchmark_results}

Every flight arrived on both maps, along the same path. ESDF speed-up, log-odds time / ESDF time (geometric mean over the scenes):

| planner | clearance check | local cycle | global plan | planning total | mapping total | compute total |
|---|---|---|---|---|---|---|
| astar | 19.32x | 10.45x | 2.37x | 3.64x | 0.21x | 0.28x |
| theta | 20.45x | 9.25x | 1.58x | 2.28x | 0.19x | 0.28x |
| dijkstra | 15.91x | 10.71x | 2.00x | 2.15x | 0.21x | 0.90x |
| dstar | 18.37x | 8.06x | 1.42x | 1.85x | 0.17x | 0.28x |
| rrt | 16.27x | 8.38x | 3.75x | 5.57x | 0.16x | 0.21x |
| rrt_star | 15.25x | 7.65x | 2.13x | 2.31x | 0.15x | 0.34x |
| rrt_connect | 15.61x | 6.18x | 4.34x | 5.45x | 0.17x | 0.23x |
| **all planners** | **17.21x** | **8.54x** | **2.33x** | **3.02x** | **0.18x** | **0.32x** |

The ESDF plans faster; keeping its distances up to date makes mapping slower.

![](check_ns.png)
![](local_total_ms.png)
![](plan_total_ms.png)
![](mapping_total_ms.png)
![](compute_total_ms.png)
