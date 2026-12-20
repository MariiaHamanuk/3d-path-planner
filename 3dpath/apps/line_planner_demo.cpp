/** @file line_planner_demo.cpp
 * @brief Flies the drone along a line with the Line planners. The drone must already be flying.
 *
 * Usage: ros2 run path3d line_planner_demo <yaw_deg> <distance_m> [world]
 *   yaw_deg     direction of the line in the world frame, degrees counter-clockwise from east
 *               (0 = east, 90 = north)
 *   distance_m  length of the line, m
 *   world       default | city (must be the world the simulation runs)
 *
 * Before you run it: arm the drone, take off and put it in GUIDED mode (for example with
 * QGroundControl's Takeoff, or in MAVProxy: `mode guided`, `arm throttle`, `takeoff 5`). The line
 * starts where the drone is, at the same height, and the demo flies it at 2 m/s. At the end of the
 * line the drone stays there. Press Ctrl-C to stop the demo.
 * Tutorial: docs/tutorial_line_planner.md.
 */
#include "io/mavsdk_vehicle.hpp"
#include "io/sim_reader.hpp"
#include "pipeline/factories.hpp"
#include "pipeline/pipeline.hpp"
#include "planning/global/line_global_planner.hpp"
#include "planning/local/line_local_planner.hpp"
#include "visualization/log_odds_map_visualizer.hpp"
#include "visualization/plan_visualizer.hpp"

#include <chrono>
#include <cmath>
#include <iostream>
#include <numbers>
#include <string>
#include <utility>

using namespace std::chrono_literals;

int main(int argc, char** argv) {
	if (argc < 3) {
		std::cerr << "usage: line_planner_demo <yaw_deg> <distance_m> [world]\n";
		return 2;
	}
	const double yaw = std::stod(argv[1]) * std::numbers::pi / 180.0;
	const double distance = std::stod(argv[2]);
	const std::string world = argc > 3 ? argv[3] : "default";

	using namespace path3d;

	RunOptions options;
	options.config.mapping.keyframe_period = 1000ms;  // the planners' maps are ready sooner
	options.config.mapping.publish_period = 0.1;
	options.period = 1s;  // how often on_tick reports

	// The line: from where the drone is when it is ready, `distance` m in the direction `yaw`, at the same height.
	const auto line_end = [&](const Eigen::Vector3d& start) {
		const Eigen::Vector3d goal = start + distance * Eigen::Vector3d(std::cos(yaw), std::sin(yaw), 0.0);
		std::cout << "flying from " << start.transpose() << " to " << goal.transpose() << "\n";
		return goal;
	};

	Topic<TrajectoryPlannerReport> reports;  // the line planner publishes none; the visualizer wants the topic
	const RunEnd end = run_pipeline<LogOddsGridMap>(
	    {.mapper = init::log_odds_mapper({.resolution = 0.5, .max_range = 30.0}),
	     .reader = init::sim_reader({.world_frame = world}),
	     .vehicle = init::mavsdk_vehicle({}),
	     .global_planner = init::global_planner<LineGlobalPlanner>(),
	     .local_planner = init::local_planner<LineLocalPlanner>(2.0)},  // m/s
	    line_end, options,
	    // Visualizers, kept while the drone flies.
	    [&](Pipeline<LogOddsGridMap>& pipeline) {
		    return std::pair{std::make_unique<LogOddsMapVisualizer>(pipeline.map_updates(), LogOddsMapVisualizerConfig{.frame_id = world, .rate_hz = 5.0}),
		                     std::make_unique<PlanVisualizer>(pipeline.routes().down(), pipeline.sensors().pose, pipeline.trajectories(), reports,
		                                                      PlanVisualizerConfig{.frame_id = world})};
	    },
	    // Report until the drone arrives.
	    [](Pipeline<LogOddsGridMap>& pipeline, auto&) {
		    const double left = (*pipeline.uav().position() - *pipeline.goal()).norm();
		    std::cout << "distance to the goal: " << left << " m\n";
		    return left > 0.5;
	    });
	std::cout << (end == RunEnd::Done ? "arrived" : to_string(end)) << "\n";
}
