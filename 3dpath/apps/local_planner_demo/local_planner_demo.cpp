/** @file local_planner_demo.cpp
 * @brief Flies the drone to a goal around obstacles: a global planner plans the path, the
 * TrajectoryLocalPlanner flies it. The drone must already be flying.
 *
 * Usage: ros2 run path3d local_planner_demo <x> <y> <z> [world] [planner] [map] [--profile]
 *   x y z    the goal in the world frame (ENU: x east, y north, z up), m
 *   world    default | city (must be the world the simulation runs)
 *   planner  astar (default) | theta | dijkstra | dstar | rrt | rrt_star | rrt_connect
 *   map      log_odds (default) | esdf (the log-odds grid with distance fields)
 *   --profile  record timings and flight metrics to data/<world>_<planner>.csv
 *
 * Before you run it: arm the drone, take off and put it in GUIDED mode (for example with
 * QGroundControl's Takeoff, or in MAVProxy: `mode guided`, `arm throttle`, `takeoff 5`). At the goal
 * the drone hovers until you press Ctrl-C; the demo also stops when the drone is disarmed (for
 * example after a crash) or leaves GUIDED mode.
 *
 * It logs what explains a crash: when and how far ahead the path got blocked, at what speed and
 * braking distance, emergency stops, how old the map was, flying where the camera does not look,
 * getting close to obstacles, the drone flying away from the plan, and every request with the time
 * its answer took. Foxglove shows the global path (/planner/planned_path), the flown path
 * (/planner/path), the smoothed local path (/planner/local_path), the trajectory
 * (/planner/trajectory) and the stop point (/planner/stop_point); the map is on the /map topics
 * (log_odds) or the /esdf topics (esdf).
 */
#include "flight_log.hpp"

#include "core/logging.hpp"
#include "io/mavsdk_vehicle.hpp"
#include "io/sim_reader.hpp"
#include "pipeline/factories.hpp"
#include "pipeline/pipeline.hpp"
#include "planning/global/d_star_lite_global_planner.hpp"
#include "planning/global/grid_global_planners.hpp"
#include "planning/global/sampling_global_planners.hpp"
#include "profiling/collector.hpp"
#include "visualization/esdf_map_visualizer.hpp"
#include "visualization/log_odds_map_visualizer.hpp"
#include "visualization/plan_visualizer.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <concepts>
#include <iostream>
#include <memory>
#include <optional>
#include <string>
#include <string_view>
#include <type_traits>

using namespace std::chrono_literals;

namespace {

using namespace path3d;

constexpr std::array<std::string_view, 7> kPlanners = {"astar", "theta", "dijkstra", "dstar", "rrt", "rrt_star", "rrt_connect"};

/// A global planner factory for every map: the planner class is picked by `name` (one of kPlanners),
/// the map type by the Pipeline it goes to.
auto named_global_planner(std::string name, SearchPlannerConfig config) {
	return [name = std::move(name), config]<class M>(MapClient<M>& map, UavClient& uav, const Eigen::Vector3d& goal) -> std::unique_ptr<GlobalPlanner<M>> {
		if (name == "astar") return std::make_unique<AStarGlobalPlanner<M>>(map, uav, goal, config);
		if (name == "theta") return std::make_unique<LazyThetaStarGlobalPlanner<M>>(map, uav, goal, config);
		if (name == "dijkstra") return std::make_unique<AStarGlobalPlanner<M, ZeroHeuristic>>(map, uav, goal, config);
		if (name == "dstar") return std::make_unique<DStarLiteGlobalPlanner<M>>(map, uav, goal, config);
		if (name == "rrt") return std::make_unique<RrtGlobalPlanner<M>>(map, uav, goal, config);
		if (name == "rrt_star") return std::make_unique<RrtStarGlobalPlanner<M>>(map, uav, goal, config);
		return std::make_unique<RrtConnectGlobalPlanner<M>>(map, uav, goal, config);
	};
}

/// What the demo keeps while it flies: its visualizers, its log and when to print the next status.
struct DemoState {
	std::unique_ptr<Thread> map_visualizer;
	std::unique_ptr<PlanVisualizer> plan_visualizer;
	FlightLog& log;
	bool arrived = false;
	std::chrono::steady_clock::time_point next_status = std::chrono::steady_clock::now();
	std::optional<TimeSec> sim_start = {};  ///< for the real-time factor
	std::chrono::steady_clock::time_point wall_start = {};
};

}

int main(int argc, char** argv) {
	const bool profile = argc > 1 && std::string_view(argv[argc - 1]) == "--profile";
	if (profile) --argc;
	if (argc < 4) {
		std::cerr << "usage: local_planner_demo <x> <y> <z> [world] [astar | theta | dijkstra | dstar | rrt | rrt_star | rrt_connect] [log_odds | esdf] [--profile]\n";
		return 2;
	}
	const Eigen::Vector3d goal(std::stod(argv[1]), std::stod(argv[2]), std::stod(argv[3]));
	const std::string world = argc > 4 ? argv[4] : "default";
	const std::string planner_name = argc > 5 ? argv[5] : "astar";
	const std::string map_name = argc > 6 ? argv[6] : "log_odds";
	if (std::ranges::find(kPlanners, planner_name) == kPlanners.end()) {
		std::cerr << "unknown planner '" << planner_name << "'\n";
		return 2;
	}

	SearchPlannerConfig global_config;
	global_config.margin = 1.0;

	TrajectoryLocalPlannerConfig local_config;
	local_config.margin = 0.5;
	local_config.global_margin = global_config.margin;

	const auto global_planner = named_global_planner(planner_name, global_config);
	Topic<TrajectoryPlannerReport> reports;
	const auto reader = init::sim_reader({.world_frame = world});
	const auto vehicle = init::mavsdk_vehicle({});
	const auto local_planner = init::trajectory_local_planner(local_config, reports);

	RunOptions options;
	options.config.mapping.keyframe_period = 1000ms;
	options.config.mapping.publish_period = 0.1;

	std::optional<profiling::Collector> profiler;
	const auto start = [&](const Eigen::Vector3d& from) -> Eigen::Vector3d {
		if (profile) profiler.emplace("data/" + world + "_" + planner_name + ".csv");
		std::cout << "flying from " << from.transpose() << " to " << goal.transpose() << " with " << planner_name << " on " << map_name << "\n";
		return goal;
	};

	const auto attach = [&](auto& pipeline) {
		using Map = typename std::remove_reference_t<decltype(pipeline)>::Map;
		std::unique_ptr<Thread> map_visualizer;
		if constexpr (std::same_as<Map, EsdfGridMap>) {
			map_visualizer = std::make_unique<EsdfMapVisualizer>(pipeline.map_updates(), EsdfMapVisualizerConfig{.frame_id = world, .rate_hz = 5.0});
		} else {
			map_visualizer = std::make_unique<LogOddsMapVisualizer>(pipeline.map_updates(), LogOddsMapVisualizerConfig{.frame_id = world, .rate_hz = 5.0});
		}
		return DemoState{
		    .map_visualizer = std::move(map_visualizer),
		    .plan_visualizer = std::make_unique<PlanVisualizer>(pipeline.routes().down(), pipeline.sensors().pose, pipeline.trajectories(), reports,
		                                                        PlanVisualizerConfig{.frame_id = world}),
		    .log = pipeline.logger().template add<FlightLog>(reports, pipeline.routes().up(), FlightLog::Limits{.close = local_config.margin}),
		};
	};

	// Once per flight: at the goal, or at the end if it never got there.
	const auto save_metrics = [&](auto& pipeline, DemoState& state) {
		if (!profiler) return;
		const std::chrono::duration<double> wall_time = std::chrono::steady_clock::now() - state.wall_start;
		if (state.sim_start) profiling::record_value("simulation::rtf", (pipeline.uav().pose()->stamp - *state.sim_start) / wall_time.count());
		profiling::record_value("flight::arrived", state.arrived);
		profiling::record_value("flight::duration_s", state.log.duration());
		profiling::record_value("mapper::dropped_frames", pipeline.mapping().dropped_count());
		profiling::record_value("mapper::unsynced_frames", pipeline.mapping().unsynced_count());
		profiling::record_value("local_planner::request_timeouts", pipeline.local_thread().request_timeout_count());
		profiling::record_value("local_planner::stale_routes", pipeline.local_thread().stale_route_count());
		profiling::record_value("commander::holds", pipeline.commander().hold_count());
		profiler.reset();
	};

	const auto on_tick = [&](auto& pipeline, DemoState& state) {
		if (!state.sim_start) {
			state.sim_start = pipeline.uav().pose()->stamp;
			state.wall_start = std::chrono::steady_clock::now();
		}
		if (!state.arrived && state.log.arrived()) {
			state.arrived = true;
			std::cout << "arrived: holding the drone at the goal; press Ctrl-C to stop\n";
			state.log.summary();
			save_metrics(pipeline, state);
		}
		if (!state.arrived && std::chrono::steady_clock::now() >= state.next_status) {
			state.next_status += 1s;
			state.log.status(goal);
			std::cout << "          requests " << pipeline.local_thread().sent_request_count() << " (timed out " << pipeline.local_thread().request_timeout_count()
			          << ", stale answers " << pipeline.local_thread().stale_route_count() << "), global plans " << pipeline.global_thread().plan_call_count()
			          << ", commander holds " << pipeline.commander().hold_count() << "\n";
		}
		return true;
	};

	const auto on_end = [&](auto& pipeline, DemoState& state, RunEnd end) {
		if (end == RunEnd::NotReady) return;
		std::cout << to_string(end) << "\n";
		state.log.summary();
		save_metrics(pipeline, state);
	};

	const LogOddsMapperConfig mapper_config{.resolution = 0.5, .max_range = 30.0};
	if (map_name == "log_odds") {
		run_pipeline<LogOddsGridMap>({.mapper = init::log_odds_mapper(mapper_config),
		                              .reader = reader,
		                              .vehicle = vehicle,
		                              .global_planner = global_planner,
		                              .local_planner = local_planner},
		                             start, options, attach, on_tick, on_end);
	} else if (map_name == "esdf") {
		run_pipeline<EsdfGridMap>({.mapper = init::esdf_mapper({.log_odds = mapper_config, .max_distance = 2.0}),
		                           .reader = reader,
		                           .vehicle = vehicle,
		                           .global_planner = global_planner,
		                           .local_planner = local_planner},
		                          start, options, attach, on_tick, on_end);
	} else {
		std::cerr << "unknown map '" << map_name << "': log_odds | esdf\n";
		return 2;
	}
	return 0;
}
