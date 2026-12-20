/** @file local_planner_demo.cpp
 * @brief Flies the drone to a goal around obstacles: a global planner plans the path, the
 * TrajectoryLocalPlanner flies it. The drone must already be flying.
 *
 * Usage: ros2 run path3d local_planner_demo <x> <y> <z> [world] [planner] [map] [--profile]
 *   x y z    the goal in the world frame (ENU: x east, y north, z up), m
 *   world    default | city (must be the world the simulation runs)
 *   planner  astar (default) | theta | dijkstra | dstar | rrt | rrt_star | rrt_connect
 *   map      log_odds (default) | esdf (the log-odds grid with distance fields)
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

#include <chrono>
#include <concepts>
#include <iostream>
#include <optional>
#include <string>
#include <string_view>
#include <thread>

using namespace std::chrono_literals;

namespace {

using namespace path3d;

constexpr const char* kPlanners = "astar | theta | dijkstra | dstar | rrt | rrt_star | rrt_connect";
constexpr const char* kMaps = "log_odds | esdf";

/// What the command line asks for.
struct Options {
	Eigen::Vector3d goal;
	std::string world;
	std::string planner_name;
	bool profile = false;
};

template <class Map>
using GlobalPlannerFactory = decltype(Pipeline<Map>::Factories::global_planner);

/// The factory of the global planner called `name` (one of kPlanners) on Map; empty for another name.
template <class Map>
GlobalPlannerFactory<Map> global_planner(const std::string& name, const SearchPlannerConfig& config) {
	if (name == "astar") return init::global_planner<AStarGlobalPlanner<Map>>(config);
	if (name == "theta") return init::global_planner<LazyThetaStarGlobalPlanner<Map>>(config);
	if (name == "dijkstra") return init::global_planner<AStarGlobalPlanner<Map, ZeroHeuristic>>(config);
	if (name == "dstar") return init::global_planner<DStarLiteGlobalPlanner<Map>>(config);
	if (name == "rrt") return init::global_planner<RrtGlobalPlanner<Map>>(config);
	if (name == "rrt_star") return init::global_planner<RrtStarGlobalPlanner<Map>>(config);
	if (name == "rrt_connect") return init::global_planner<RrtConnectGlobalPlanner<Map>>(config);
	return {};
}

/// Flies to the goal on a Map built by `mapper` and shown in Foxglove by a MapVisualizer.
template <class Map, class MapVisualizer, class MapVisualizerConfig>
    requires std::constructible_from<MapVisualizer, Topic<typename Map::Update>&, const MapVisualizerConfig&>
int fly(const Options& options, decltype(Pipeline<Map>::Factories::mapper) mapper, const MapVisualizerConfig& map_visualizer_config) {
	SearchPlannerConfig global_config;
	global_config.margin = 1.0;

	TrajectoryLocalPlannerConfig local_config;
	local_config.margin = 0.5;
	local_config.global_margin = global_config.margin;

	GlobalPlannerFactory<Map> global = global_planner<Map>(options.planner_name, global_config);

	if (!global) {
		std::cerr << "unknown planner '" << options.planner_name << "': " << kPlanners << "\n";
		return 2;
	}

	PipelineConfig pipeline_config;
	pipeline_config.mapping.keyframe_period = 1000ms;
	pipeline_config.mapping.publish_period = 0.1;

	Topic<TrajectoryPlannerReport> reports;
	Pipeline<Map> pipeline({.mapper = std::move(mapper),
	                        .reader = init::sim_reader({.world_frame = options.world}),
	                        .vehicle = init::mavsdk_vehicle({}),
	                        .global_planner = std::move(global),
	                        .local_planner = init::trajectory_local_planner(local_config, reports)},
	                       pipeline_config);

	MapVisualizer map_visualizer(pipeline.map_updates(), map_visualizer_config);
	PlanVisualizer plan_visualizer(pipeline.routes().down(), pipeline.sensors().pose, pipeline.trajectories(), reports, {.frame_id = options.world});
	FlightLog& log = pipeline.logger().template add<FlightLog>(reports, pipeline.routes().up(), FlightLog::Limits{.close = local_config.margin});

	if (!pipeline.wait_until_ready()) return 0;
	std::cout << "flying from " << pipeline.uav().position()->transpose() << " to " << options.goal.transpose() << " with " << options.planner_name << "\n";
	std::optional<profiling::Collector> profiler;
	if (options.profile) profiler.emplace("data/" + options.world + "_" + options.planner_name + ".csv");
	const TimeSec sim_start = pipeline.uav().pose()->stamp;
	const auto wall_start = std::chrono::steady_clock::now();
	pipeline.fly_to(options.goal);

	// Log with a status line every second. At the goal the planner keeps the drone there (the demo
	// must not end: the autopilot would go on extrapolating the last setpoint) until Ctrl-C, or until
	// the drone stops taking our setpoints (disarmed, e.g. after a crash, or another mode).
	auto next_status = std::chrono::steady_clock::now();
	bool arrived = false;
	std::string ended = "stopped (Ctrl-C)";
	const auto save_metrics = [&] {
		const std::chrono::duration<double> wall_time = std::chrono::steady_clock::now() - wall_start;
		profiling::record_value("simulation::rtf", (pipeline.uav().pose()->stamp - sim_start) / wall_time.count());
		profiling::record_value("flight::arrived", arrived);
		profiling::record_value("flight::duration_s", log.duration());
		profiling::record_value("mapper::dropped_frames", pipeline.mapping().dropped_count());
		profiling::record_value("mapper::unsynced_frames", pipeline.mapping().unsynced_count());
		profiling::record_value("local_planner::request_timeouts", pipeline.local_thread().request_timeout_count());
		profiling::record_value("local_planner::stale_routes", pipeline.local_thread().stale_route_count());
		profiling::record_value("commander::holds", pipeline.commander().hold_count());
		profiler.reset();
	};
	while (!pipeline.interrupted()) {
		pipeline.logger().process();
		if (!arrived && log.arrived()) {
			arrived = true;
			std::cout << "arrived: holding the drone at the goal; press Ctrl-C to stop\n";
			log.summary();
			save_metrics();
		}
		if (!pipeline.flying()) {
			const auto state = pipeline.vehicle_state();
			ended = state && !state->armed ? "stopped: the drone was disarmed (a crash?)" : "stopped: the drone left GUIDED mode";
			break;
		}
		if (std::chrono::steady_clock::now() >= next_status) {
			next_status += 1s;
			if (!arrived) {
				log.status(options.goal);
				std::cout << "          requests " << pipeline.local_thread().sent_request_count() << " (timed out " << pipeline.local_thread().request_timeout_count()
				          << ", stale answers " << pipeline.local_thread().stale_route_count() << "), global plans " << pipeline.global_thread().plan_call_count()
				          << ", commander holds " << pipeline.commander().hold_count() << "\n";
			}
		}
		std::this_thread::sleep_for(100ms);
	}
	pipeline.stop();
	pipeline.logger().process();
	std::cout << ended << "\n";
	log.summary();
	save_metrics();
	return 0;
}

}

int main(int argc, char** argv) {
	const bool profile = std::string_view(argv[argc - 1]) == "--profile";
	if (profile) --argc;
	if (argc < 4) {
		std::cerr << "usage: local_planner_demo <x> <y> <z> [world] [" << kPlanners << "] [" << kMaps << "] [--profile]\n";
		return 2;
	}
	const Options options{.goal = Eigen::Vector3d(std::stod(argv[1]), std::stod(argv[2]), std::stod(argv[3])),
	                      .world = argc > 4 ? argv[4] : "default",
	                      .planner_name = argc > 5 ? argv[5] : "astar",
	                      .profile = profile};
	const std::string map_name = argc > 6 ? argv[6] : "log_odds";

	const LogOddsMapperConfig mapper_config{.resolution = 0.5, .max_range = 30.0};
	if (map_name == "log_odds") {
		return fly<LogOddsGridMap, LogOddsMapVisualizer>(options, init::log_odds_mapper(mapper_config),
		                                                 LogOddsMapVisualizerConfig{.frame_id = options.world, .rate_hz = 5.0});
	}
	if (map_name == "esdf") {
		return fly<EsdfGridMap, EsdfMapVisualizer>(options, init::esdf_mapper({.log_odds = mapper_config, .max_distance = 2.0}),
		                                           EsdfMapVisualizerConfig{.frame_id = options.world, .rate_hz = 5.0});
	}
	std::cerr << "unknown map '" << map_name << "': " << kMaps << "\n";
	return 2;
}
