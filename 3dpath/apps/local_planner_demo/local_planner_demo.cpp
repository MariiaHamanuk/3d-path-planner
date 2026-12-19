/** @file local_planner_demo.cpp
 * @brief Flies the drone to a goal around obstacles: a global planner plans the path, the
 * TrajectoryLocalPlanner flies it. The drone must already be flying.
 *
 * Usage: ros2 run path3d local_planner_demo <x> <y> <z> [world] [planner]
 *   x y z    the goal in the world frame (ENU: x east, y north, z up), m
 *   world    default | city (must be the world the simulation runs)
 *   planner  astar (default) | theta | dijkstra | dstar | rrt | rrt_star | rrt_connect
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
 * (/planner/trajectory) and the stop point (/planner/stop_point).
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
#include "visualization/log_odds_map_visualizer.hpp"
#include "visualization/plan_visualizer.hpp"

#include <chrono>
#include <iostream>
#include <string>
#include <thread>

using namespace std::chrono_literals;

namespace {

using GlobalPlannerFactory = decltype(path3d::Pipeline<path3d::LogOddsGridMap>::Factories::global_planner);

constexpr const char* kPlanners = "astar | theta | dijkstra | dstar | rrt | rrt_star | rrt_connect";

/// The factory of the global planner called `name` (one of kPlanners); empty for another name.
GlobalPlannerFactory global_planner(const std::string& name, const path3d::SearchPlannerConfig& config) {
	using namespace path3d;
	if (name == "astar") return init::global_planner<AStarGlobalPlanner<LogOddsGridMap>>(config);
	if (name == "theta") return init::global_planner<LazyThetaStarGlobalPlanner<LogOddsGridMap>>(config);
	if (name == "dijkstra") return init::global_planner<AStarGlobalPlanner<LogOddsGridMap, ZeroHeuristic>>(config);
	if (name == "dstar") return init::global_planner<DStarLiteGlobalPlanner<LogOddsGridMap>>(config);
	if (name == "rrt") return init::global_planner<RrtGlobalPlanner<LogOddsGridMap>>(config);
	if (name == "rrt_star") return init::global_planner<RrtStarGlobalPlanner<LogOddsGridMap>>(config);
	if (name == "rrt_connect") return init::global_planner<RrtConnectGlobalPlanner<LogOddsGridMap>>(config);
	return {};
}

}

int main(int argc, char** argv) {
	using namespace path3d;

	if (argc < 4) {
		std::cerr << "usage: local_planner_demo <x> <y> <z> [world] [" << kPlanners << "]\n";
		return 2;
	}
	const Eigen::Vector3d goal(std::stod(argv[1]), std::stod(argv[2]), std::stod(argv[3]));
	const std::string world = argc > 4 ? argv[4] : "default";
	const std::string planner_name = argc > 5 ? argv[5] : "astar";

	SearchPlannerConfig global_config;
	global_config.margin = 1.0;

	TrajectoryLocalPlannerConfig local_config;
	local_config.margin = 0.5;
	local_config.global_margin = global_config.margin;

	GlobalPlannerFactory global = global_planner(planner_name, global_config);

	if (!global) {
		std::cerr << "unknown planner '" << planner_name << "': " << kPlanners << "\n";
		return 2;
	}

	PipelineConfig pipeline_config;
	pipeline_config.mapping.keyframe_period = 1000ms;
	pipeline_config.mapping.publish_period = 0.1;

	Topic<TrajectoryPlannerReport> reports;
	Pipeline<LogOddsGridMap> pipeline({.mapper = init::log_odds_mapper({.resolution = 0.5, .max_range = 30.0}),
	                                   .reader = init::sim_reader({.world_frame = world}),
	                                   .vehicle = init::mavsdk_vehicle({}),
	                                   .global_planner = std::move(global),
	                                   .local_planner = init::trajectory_local_planner(local_config, reports)},
	                                  pipeline_config);

	LogOddsMapVisualizer map_visualizer(pipeline.map_updates(), {.frame_id = world, .rate_hz = 5.0});
	PlanVisualizer plan_visualizer(pipeline.routes().down(), pipeline.sensors().pose, pipeline.trajectories(), reports, {.frame_id = world});
	FlightLog& log = pipeline.logger().add<FlightLog>(reports, pipeline.routes().up(), FlightLog::Limits{.close = local_config.margin});

	if (!pipeline.wait_until_ready()) return 0;
	std::cout << "flying from " << pipeline.uav().position()->transpose() << " to " << goal.transpose() << " with " << planner_name << "\n";
	pipeline.fly_to(goal);

	// Log with a status line every second. At the goal the planner keeps the drone there (the demo
	// must not end: the autopilot would go on extrapolating the last setpoint) until Ctrl-C, or until
	// the drone stops taking our setpoints (disarmed, e.g. after a crash, or another mode).
	auto next_status = std::chrono::steady_clock::now();
	bool arrived = false;
	std::string ended = "stopped (Ctrl-C)";
	while (!pipeline.interrupted()) {
		pipeline.logger().process();
		if (!arrived && log.arrived()) {
			arrived = true;
			std::cout << "arrived: holding the drone at the goal; press Ctrl-C to stop\n";
			log.summary();
		}
		if (!pipeline.flying()) {
			const auto state = pipeline.vehicle_state();
			ended = state && !state->armed ? "stopped: the drone was disarmed (a crash?)" : "stopped: the drone left GUIDED mode";
			break;
		}
		if (std::chrono::steady_clock::now() >= next_status) {
			next_status += 1s;
			if (!arrived) {
				log.status(goal);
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
	return 0;
}
