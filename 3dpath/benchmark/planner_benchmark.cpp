/** @file planner_benchmark.cpp
 * @brief Compares the global planners on the benchmark scenes, without the simulation.
 *
 * Usage: ros2 run path3d planner_benchmark [csv_path] [resolution_m]
 *   csv_path      where to write the results (default benchmark.csv)
 *   resolution_m  voxel size of the scene maps (default 0.5)
 *
 * For every scene (see benchmark_scenes()) every planner plans from the start to the goal of the
 * scene. A* and Lazy Theta* are deterministic: they plan kTimingRuns times and the time is the
 * median. RRT, RRT-Connect and RRT* plan kSamplingRuns times, each with another seed (request ids
 * 1, 2, ..., as in flight), and report averages over the runs that found a path.
 *
 * What a planner returns (found, waypoints, time) is measured on the real planner. How much the
 * search worked (expanded voxels, tree nodes) the planners do not report, so the benchmark runs
 * the same algorithm on the same search space directly. The scene starts are free, so the planner
 * does not move its start and both runs search the same thing.
 *
 * It prints a table per scene and writes all rows to the CSV file. Run it with
 * scripts/run_benchmark.sh.
 */
#include "scenes.hpp"

#include "mapping/log_odds_grid_map.hpp"
#include "pipeline/clients.hpp"
#include "planning/core/global_planner.hpp"
#include "planning/costs/length_cost.hpp"
#include "planning/global/algorithms/a_star.hpp"
#include "planning/global/algorithms/heuristics.hpp"
#include "planning/global/algorithms/lazy_theta_star.hpp"
#include "planning/global/algorithms/rrt.hpp"
#include "planning/global/algorithms/rrt_connect.hpp"
#include "planning/global/algorithms/rrt_star.hpp"
#include "planning/global/grid_global_planners.hpp"
#include "planning/global/sampling_global_planners.hpp"
#include "planning/global/search_planner_common.hpp"
#include "planning/search_spaces/continuous_search_space.hpp"
#include "planning/search_spaces/grid_line_of_sight_cost.hpp"
#include "planning/search_spaces/grid_map_search_space.hpp"

#include <Eigen/Core>
#include <Eigen/Geometry>

#include <algorithm>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <fstream>
#include <functional>
#include <iostream>
#include <memory>
#include <numeric>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace {

using namespace path3d;
using Map = LogOddsGridMap;
using PlannerPtr = std::unique_ptr<GlobalPlanner<Map, ReplanRequest, GlobalPath>>;

/// Plans of a deterministic planner; the time is their median.
constexpr int kTimingRuns = 3;
/// Plans of a sampling planner, each with another seed.
constexpr int kSamplingRuns = 20;

/// One planner in the comparison.
struct Contender {
	std::string name;
	int runs = kTimingRuns;
	/// Each run uses another seed, so the work of the search is measured in every run, not once.
	bool seeded = false;
	std::function<PlannerPtr(MapClient<Map>&, UavClient&, const Eigen::Vector3d&, const SearchPlannerConfig&)> make;
	/// Expanded voxels (grid search) or tree nodes (sampling) of the search the planner runs for
	/// `request_id` on this scene.
	std::function<std::size_t(const Map&, const Scene&, const SearchPlannerConfig&, std::uint64_t request_id)> explored;
};

/// One planner on one scene. Length, climb and waypoints are averages over the runs that found a path.
struct Row {
	std::string scene;
	std::string planner;
	int runs = 0;
	int found = 0;
	double length = 0.0;          ///< m
	double climb = 0.0;           ///< m
	double time_median_ms = 0.0;  ///< over all runs
	double time_max_ms = 0.0;     ///< over all runs
	double explored = 0.0;        ///< average over the runs it was measured in
	double waypoints = 0.0;
};

double polyline_length(const std::vector<Eigen::Vector3d>& points) {
	double length = 0.0;
	for (std::size_t i = 1; i < points.size(); ++i) length += (points[i] - points[i - 1]).norm();
	return length;
}

/// Sum of the upward parts of the path, m.
double polyline_climb(const std::vector<Eigen::Vector3d>& points) {
	double climb = 0.0;
	for (std::size_t i = 1; i < points.size(); ++i) climb += std::max(0.0, points[i].z() - points[i - 1].z());
	return climb;
}

double median(std::vector<double> values) {
	if (values.empty()) return 0.0;
	const auto middle = values.begin() + static_cast<std::ptrdiff_t>(values.size() / 2);
	std::nth_element(values.begin(), middle, values.end());
	return *middle;
}

double mean(const std::vector<double>& values) {
	return values.empty() ? 0.0 : std::accumulate(values.begin(), values.end(), 0.0) / static_cast<double>(values.size());
}

/// The box the planners search on this scene (as GridGlobalPlanner and SamplingGlobalPlanner build it).
Eigen::AlignedBox3d bounds(const Scene& scene, const SearchPlannerConfig& config) {
	return search_bounds(scene.start, scene.goal, config.padding, config.min_altitude, config.max_altitude);
}

template <class H, class Cost = LengthCost>
Contender a_star_contender(std::string name, H heuristic = {}, Cost cost = {}) {
	return {
	    .name = std::move(name),
	    .make = [heuristic, cost](MapClient<Map>& map, UavClient& uav, const Eigen::Vector3d& goal, const SearchPlannerConfig& config) -> PlannerPtr {
		    return std::make_unique<AStarGlobalPlanner<Map, H, Cost>>(map, uav, goal, config, heuristic, cost);
	    },
	    .explored = [heuristic, cost](const Map& map, const Scene& scene, const SearchPlannerConfig& config, std::uint64_t) {
		    const GridMapSearchSpace<Map, Cost> space(map, bounds(scene, config), config.margin, config.unknown_is_free, cost);
		    return a_star(space, map.index_of(scene.start), map.index_of(scene.goal), heuristic, config.max_expansions).expanded;
	    },
	};
}

Contender lazy_theta_star_contender(std::string name) {
	return {
	    .name = std::move(name),
	    .make = [](MapClient<Map>& map, UavClient& uav, const Eigen::Vector3d& goal, const SearchPlannerConfig& config) -> PlannerPtr {
		    return std::make_unique<LazyThetaStarGlobalPlanner<Map>>(map, uav, goal, config);
	    },
	    .explored = [](const Map& map, const Scene& scene, const SearchPlannerConfig& config, std::uint64_t) {
		    const GridMapSearchSpace<Map, LengthCost> space(map, bounds(scene, config), config.margin, config.unknown_is_free);
		    return lazy_theta_star(space, map.index_of(scene.start), map.index_of(scene.goal), EuclideanHeuristic{},
		                           GridLineOfSightCost(space), config.max_expansions)
		        .expanded;
	    },
	};
}

/**
 * @brief A sampling planner P with `params`; `search` runs its algorithm directly (rrt(),
 * rrt_connect() or rrt_star()). The seed of a run is the params' seed plus the request id, as in
 * SamplingGlobalPlanner.
 */
template <class P, class Params, class Search>
Contender sampling_contender(std::string name, Params params, Search search) {
	return {
	    .name = std::move(name),
	    .runs = kSamplingRuns,
	    .seeded = true,
	    .make = [params](MapClient<Map>& map, UavClient& uav, const Eigen::Vector3d& goal, const SearchPlannerConfig& config) -> PlannerPtr {
		    return std::make_unique<P>(map, uav, goal, config, params);
	    },
	    .explored = [params, search](const Map& map, const Scene& scene, const SearchPlannerConfig& config, std::uint64_t request_id) {
		    Params seeded = params;
		    seeded.seed += request_id;
		    const ContinuousSearchSpace<Map> space(map, bounds(scene, config), config.margin, config.unknown_is_free);
		    return search(space, scene.start, scene.goal, seeded).tree_size;
	    },
	};
}

std::vector<Contender> contenders() {
	return {
	    a_star_contender("A* Octile", OctileHeuristic{}),
	    a_star_contender("A* Euclidean", EuclideanHeuristic{}),
	    a_star_contender("A* Manhattan", ManhattanHeuristic{}),
	    a_star_contender("Dijkstra", ZeroHeuristic{}),
	    a_star_contender("A* Octile climb x2", OctileHeuristic{}, LengthCost{.climb_cost = 2.0}),
	    lazy_theta_star_contender("Lazy Theta*"),
	    sampling_contender<RrtGlobalPlanner<Map>>("RRT", RrtParams{},
	                                              [](const auto& space, const Eigen::Vector3d& start, const Eigen::Vector3d& goal, const RrtParams& params) {
		                                              return rrt(space, start, goal, params);
	                                              }),
	    sampling_contender<RrtConnectGlobalPlanner<Map>>("RRT-Connect", RrtConnectParams{},
	                                                     [](const auto& space, const Eigen::Vector3d& start, const Eigen::Vector3d& goal, const RrtConnectParams& params) {
		                                                     return rrt_connect(space, start, goal, params);
	                                                     }),
	    sampling_contender<RrtStarGlobalPlanner<Map>>("RRT*", RrtStarParams{},
	                                                  [](const auto& space, const Eigen::Vector3d& start, const Eigen::Vector3d& goal, const RrtStarParams& params) {
		                                                  return rrt_star(space, start, goal, params);
	                                                  }),
	};
}

/// Builds the planner on its own copy of the scene map and plans `contender.runs` times.
Row run(const Scene& scene, const LogOddsUpdate& map_update, const Contender& contender, const SearchPlannerConfig& config) {
	Topic<Map::Update> updates;
	Topic<StampedPose> poses;
	MapClient<Map> map(updates);
	UavClient uav(poses);
	updates.publish(map_update);
	const PlannerPtr planner = contender.make(map, uav, scene.goal, config);
	if (!planner->prepare()) throw std::runtime_error("the map of scene " + scene.name + " did not reach the planner");

	Row row{.scene = scene.name, .planner = contender.name, .runs = contender.runs};
	std::vector<double> times;
	std::vector<double> explored;
	for (int i = 0; i < contender.runs; ++i) {
		ReplanRequest request;
		request.id = static_cast<std::uint64_t>(i + 1);
		request.position = scene.start;
		const auto begin = std::chrono::steady_clock::now();
		const GlobalPath path = planner->plan(request);
		times.push_back(std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - begin).count());
		/// a deterministic search does the same work every run: measure it once
		if (contender.seeded || i == 0) explored.push_back(static_cast<double>(contender.explored(map.map(), scene, config, request.id)));
		if (path.status != PlanStatus::Ok || path.waypoints.size() < 2) continue;
		++row.found;
		row.length += polyline_length(path.waypoints);
		row.climb += polyline_climb(path.waypoints);
		row.waypoints += static_cast<double>(path.waypoints.size());
	}
	row.time_median_ms = median(times);
	row.time_max_ms = *std::max_element(times.begin(), times.end());
	row.explored = mean(explored);
	if (row.found > 0) {
		row.length /= row.found;
		row.climb /= row.found;
		row.waypoints /= row.found;
	}
	return row;
}

std::vector<Row> run_scene(const Scene& scene, double resolution) {
	const LogOddsUpdate map_update = scene_map(scene, resolution);
	SearchPlannerConfig config;
	config.max_altitude = scene.max_altitude;

	std::vector<Row> rows;
	for (const Contender& contender : contenders()) rows.push_back(run(scene, map_update, contender, config));
	return rows;
}

void print(const Scene& scene, const std::vector<Row>& rows) {
	std::printf("\n%s: %s\n", scene.name.c_str(), scene.description.c_str());
	std::printf("  %-20s %7s %10s %9s %11s %10s %12s %10s\n", "planner", "found", "length m", "climb m", "median ms", "max ms", "explored",
	            "waypoints");
	for (const Row& row : rows) {
		const std::string found = std::to_string(row.found) + "/" + std::to_string(row.runs);
		if (row.found == 0) {
			std::printf("  %-20s %7s %10s %9s %11.2f %10.2f %12.0f %10s\n", row.planner.c_str(), found.c_str(), "-", "-", row.time_median_ms,
			            row.time_max_ms, row.explored, "-");
		} else {
			std::printf("  %-20s %7s %10.2f %9.2f %11.2f %10.2f %12.0f %10.1f\n", row.planner.c_str(), found.c_str(), row.length, row.climb,
			            row.time_median_ms, row.time_max_ms, row.explored, row.waypoints);
		}
	}
}

}

int main(int argc, char** argv) {
	const std::string csv_path = argc > 1 ? argv[1] : "benchmark.csv";
	const double resolution = argc > 2 ? std::stod(argv[2]) : 0.5;

	std::ofstream csv(csv_path);
	if (!csv) {
		std::cerr << "cannot write " << csv_path << "\n";
		return 1;
	}
	csv << "scene,planner,runs,found,length_m,climb_m,time_median_ms,time_max_ms,explored,waypoints\n";

#ifdef NDEBUG
	const char* build = "optimized build";
#else
	const char* build = "DEBUG BUILD: times are not comparable";
#endif
	std::printf("Global planners on the benchmark scenes, voxel %.2f m, %s.\n", resolution, build);
	std::printf("A*, Lazy Theta*: median of %d runs. RRT, RRT-Connect, RRT*: %d seeds, averages over the runs that found a path.\n", kTimingRuns,
	            kSamplingRuns);
	for (const Scene& scene : benchmark_scenes()) {
		const std::vector<Row> rows = run_scene(scene, resolution);
		print(scene, rows);
		for (const Row& row : rows) {
			csv << row.scene << ',' << row.planner << ',' << row.runs << ',' << row.found << ',' << row.length << ',' << row.climb << ','
			    << row.time_median_ms << ',' << row.time_max_ms << ',' << row.explored << ',' << row.waypoints << '\n';
		}
	}
	std::printf("\nResults written to %s\n", csv_path.c_str());
}
